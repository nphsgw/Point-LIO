"""Compare S1a through S3c against PLIN, preprocessing, outputs and canonical YAML."""
import io
import math
from collections import OrderedDict
from pathlib import Path
import re
import struct
import sys
import trace_format as tf


def require(condition, message):
    if not condition:
        raise ValueError(message)


def plin(path):
    with open(path, 'rb') as f:
        require(tf.exact(f,16)==b'PLIOIN01'+struct.pack('<II',1,0),'PLIN header')
        while True:
            h=f.read(24)
            if not h:return
            require(len(h)==24,'PLIN truncated header')
            kind,bs,bn,sec,nsec,n=struct.unpack('<B3xIIIII',h)
            require(kind in (1,2,3) and h[1:4]==bytes(3),'PLIN kind/reserved')
            p=tf.exact(f,n)
            require(struct.unpack_from('<II',p,4)==(sec,nsec),'PLIN stamp copy')
            yield kind,sec,nsec,p


def xyz_points(kind,p):
    f=io.BytesIO(p);r=tf.Canonical(f);r.unpack('III');size=r.unpack('I')[0];tf.exact(f,size)
    if kind==3:
        r.unpack('QIB3s');n=r.unpack('I')[0];raw=tf.exact(f,19*n)
        return [raw[i*19+4:i*19+16] for i in range(n)]
    height,width=r.unpack('II');fields={}
    for _ in range(r.unpack('I')[0]):
        name=tf.exact(f,r.unpack('I')[0]).decode();offset,datatype,count=r.unpack('IBI')
        fields[name]=(offset,datatype,count)
    big=r.unpack('B')[0];step,row=r.unpack('II');raw=tf.exact(f,r.unpack('I')[0]);r.B()
    require(not big,'big-endian PointCloud2 is outside scope (PCL does not byte-swap)')
    for name in ('x','y','z'):require(fields[name][1:]==(7,1),'xyz field must be scalar f32')
    def value(offset):
        return raw[offset:offset+4]
    return [b''.join(value(y*row+x*step+fields[k][0]) for k in ('x','y','z'))
            for y in range(height) for x in range(width)]


def from_sec(t):
    # point-lio-noetic pinned image: /opt/ros/noetic/include/ros/impl/time.h:77-94.
    # boost::math::round rounds a nonnegative half away from zero.
    require(math.isfinite(t) and 0<=t<2**32,'ROS time range')
    sec=math.floor(t);value=(t-sec)*1e9
    nsec=math.floor(value)+(value-math.floor(value)>=0.5)
    return sec+nsec//1000000000,nsec%1000000000


# src/li_initialization.cpp:5,8 initializes both callback offsets to 0.0.
# Their only later assignment is commented out (:49-54,141-146); the subtraction
# is at :222. YAML time_diff_lidar_to_imu is read but never used by the callback.
TIMEDIFF=0.0
TIME_LAG=0.0


_F32=struct.Struct('<f')
def f32(value):
    try:return _F32.unpack(_F32.pack(value))[0]
    except OverflowError:return math.copysign(math.inf,value)


def reconstruct_centroids(points,assignment,n):
    # Pinned Docker PCL: /usr/include/pcl-1.10/pcl/common/impl/centroid.hpp:
    # 856-874 (CentroidPoint::add/get), impl/accumulators.hpp:67-80 (XYZ),
    # 117-130 (curvature), 163-176 (intensity): float accumulators start at zero,
    # add in input order, then divide by the count converted to float.
    require(len(points)==20*len(assignment),'S2b reconstruction input length')
    sums=[[0.0]*5 for _ in range(n)];counts=[0]*n
    for point,a in zip(struct.iter_unpack('<5f',points),assignment):
        if a==tf.NONE:continue
        require(a<n,'S2b reconstruction assignment range')
        sums[a]=[f32(x+y) for x,y in zip(sums[a],point)];counts[a]+=1
    require(all(counts),'S2b output without contributing input')
    return b''.join(struct.pack('<5f',*(f32(x/f32(count)) for x in total))
                    for total,count in zip(sums,counts))


def read_config(path):
    """Read the two scalar keys from canonical block-style YAML, without PyYAML."""
    values={};parents=[]
    for line in Path(path).read_text().splitlines():
        line=line.split('#',1)[0].rstrip()
        if not line.strip():continue
        match=re.fullmatch(r'( *)([A-Za-z_][A-Za-z_0-9]*):\s*(.*)',line)
        if not match:continue
        spaces,key,value=match.groups();indent=len(spaces)
        while parents and indent<=parents[-1][0]:parents.pop()
        keys=[name for _,name in parents]+[key]
        if keys==['init_map_size']:
            require('init_map_size' not in values,'duplicate init_map_size');values['init_map_size']=int(value)
        if keys==['mapping','ivox_grid_resolution']:
            require('resolution' not in values,'duplicate mapping.ivox_grid_resolution');values['resolution']=float(value)
        if not value:parents.append((indent,key))
    require(set(values)=={'init_map_size','resolution'},'missing canonical YAML scalar')
    require(math.isfinite(values['resolution']) and values['resolution']>0,'invalid map resolution')
    return values['init_map_size'],values['resolution']


def reconstruct_map(xyz,resolution,capacity=1000000):
    """Independent IVox::AddPoints and §4.2, including eviction at >= capacity."""
    require(capacity>0,'invalid map capacity')
    cells=OrderedDict();evicted=[];inverse=f32(1.0/f32(resolution))
    for pid,point in enumerate(xyz):
        key=tuple(math.floor(f32(f32(v)*inverse)) for v in point)
        require(len(key)==3 and all(-2**31<=v<2**31 for v in key),'map key range')
        if key in cells:
            cells[key].append(pid);cells.move_to_end(key,last=False)
        else:
            cells[key]=[pid];cells.move_to_end(key,last=False)
            if len(cells)>=capacity:
                old,pids=cells.popitem(last=True);evicted.append((list(old),len(pids)))
    summary=bytearray()
    for key,pids in cells.items():
        summary.extend(struct.pack('<iiiI',*key,len(pids)))
        summary.extend(struct.pack('<'+'I'*len(pids),*pids))
    return bytes(summary),evicted


def initial_state_fields(path):
    """Read the canonical YAML bool and flat numeric extrinsic sequences."""
    values={};parents=[];sequence=None
    for raw in Path(path).read_text().splitlines():
        line=raw.split('#',1)[0].rstrip()
        if not line.strip():continue
        item=re.fullmatch(r'( *)-\s+(.+)',line)
        if item and sequence is not None and len(item[1])>=sequence[0]:
            values[sequence[1]].append(float(item[2]));continue
        sequence=None
        match=re.fullmatch(r'( *)([A-Za-z_][A-Za-z_0-9]*):\s*(.*)',line)
        if not match:continue
        spaces,key,value=match.groups();indent=len(spaces)
        while parents and indent<=parents[-1][0]:parents.pop()
        keys=[name for _,name in parents]+[key]
        if keys==['mapping','extrinsic_est_en']:
            require(key not in values,'duplicate mapping.extrinsic_est_en')
            require(value.lower() in ('true','false','yes','no','on','off'),'invalid mapping.extrinsic_est_en')
            values[key]=value.lower() in ('true','yes','on')
        elif keys in (['mapping','extrinsic_R'],['mapping','extrinsic_T'],['mapping','gravity']):
            require(key not in values,'duplicate mapping.'+key)
            if not value:values[key]=[];sequence=(indent,key)
            else:
                require(value.startswith('[') and value.endswith(']'),'invalid mapping.'+key)
                values[key]=[float(x.strip()) for x in value[1:-1].split(',') if x.strip()]
        if not value:parents.append((indent,key))

    # include/common_lib.h:36-47 declares these state_output fields. Their MTK
    # defaults are +0 (include/IKFoM/IKFoM_toolkit/mtk/types/vect.hpp:107-108)
    # and I (same directory, SOn.hpp:197). esekfom/esekfom.hpp:104-105 initializes
    # x_ from state(); mapping_init only changes
    # offsets (src/laserMapping.cpp:328-336). Its << initializer is row-major,
    # matching MAT_FROM_ARRAY (include/common_lib.h:87), without normalization.
    require('gravity' in values and len(values['gravity'])==3 and all(math.isfinite(x) for x in values['gravity']),'invalid or missing mapping.gravity')
    identity=[1.0,0.0,0.0,0.0,1.0,0.0,0.0,0.0,1.0]
    fields={name:[0.0]*3 for name in ('pos','vel','omg','acc','bg','ba','offset_T_L_I')}
    fields.update(rot=identity,offset_R_L_I=identity,gravity=values['gravity'])
    # src/parameters.cpp:99 defaults extrinsic_est_en to true; :119-120 reads R/T.
    if values.get('extrinsic_est_en',True):
        for key,count,field in [('extrinsic_R',9,'offset_R_L_I'),('extrinsic_T',3,'offset_T_L_I')]:
            require(key in values and len(values[key])==count,'invalid or missing mapping.'+key)
            require(all(math.isfinite(x) for x in values[key]),'nonfinite mapping.'+key)
            fields[field]=values[key]
    # In the supported imu_en=true path, first_frame_init writes gravity only
    # (laserMapping.cpp:389-392; the acc writes are comments). The acc writes
    # at :412-413 belong to the unsupported imu_en=false branch. No prediction
    # or update precedes S3b (process_measures:646-670), so acc stays +0.
    return {name:struct.pack('<'+'d'*len(v),*v) for name,v in fields.items()}


def check(trace_path,input_path,log_path,dump_path,frames_path,config_path):
    init_map_size,resolution=read_config(config_path)
    initial_fields=initial_state_fields(config_path)
    with open(trace_path,'rb') as f:tf.check(f)
    source=iter(plin(input_path));accepted=[];times={};s1a=0;s2a=0;s1b=0;s2b=0
    reverse=[0,0];empty=set();expected_empty=set();pending=None;frames={}
    clouds={};frame_points=None;voxel_input=None;imu_checked=0;centroids_checked=0
    last_rec=tf.NONE;trigger_checked=0;end_checked=0;inlet_checked=0;frame_hash=None
    imu_ids=[];imu_values={};initialization_recs=[]
    init_N=1;init_first=True;mean_acc=[0.0]*3;mean_gyr=[0.0]*3
    sync_need_init=True;init_out=None;gravity_wire=None;gravity_vector_wire=None;attitude_in=None;attitude_out=None
    s3a=0;s3b=0;s3c=0;maps=0;world_points=[];map_input=None
    with open(trace_path,'rb') as f,open(dump_path,'rb') as dump:
        require(tf.read_header(f)['mode']==0,'sources require full trace')
        input_count=0
        while True:
            stage,kind,call,frame,grp,n=struct.unpack('<BBIIII',tf.exact(f,18));p=tf.exact(f,n)
            if stage==255:break
            if stage==3:
                d=tf.decode_payload(stage,kind,p)
                pending=(d,p)
            elif stage==1:
                d=tf.decode_payload(stage,kind,p);rec=d['rec'];typ=d['type'];result=d['result']
                raw=next(source,None);require(raw is not None,'more S1a than PLIN records')
                pk,sec,nsec,message=raw
                require(rec==input_count,f'S1a rec order {rec} expected {input_count}')
                require(typ==(pk!=1),f'S1a type rec={rec}')
                last_rec=rec
                input_count+=1;s1a+=1
                if typ:
                    dr,dn=struct.unpack('<II',tf.exact(dump,8));points=tf.exact(dump,20*dn)
                    require(dr==rec,f'dump rec {dr} != {rec}')
                    if result==1:reverse[1]+=1
                    else:
                        require(pending is not None,'missing S2a');a,wire=pending
                        require(a['rec']==rec and a['n']==dn and wire[8:8+20*dn]==points,f'S2a dump rec={rec}')
                        xyz=xyz_points(pk,message);indices=a['indices']
                        require(all(x<y for x,y in zip(indices,indices[1:])),f'S2a index ordering rec={rec}')
                        for i,index in enumerate(indices):
                            require(index<len(xyz) and xyz[index]==points[20*i:20*i+12],f'S2a xyz rec={rec} point={i}')
                        s2a+=1
                        if dn==0:expected_empty.add(rec)
                    if result==2:empty.add(rec)
                    if result==0:
                        accepted.append(rec);times[rec]=float(sec)+1e-9*float(nsec);clouds[rec]=points
                    pending=None
                elif result==1:reverse[0]+=1
                elif result==0:
                    expected_time=from_sec(float(sec)+1e-9*float(nsec)-TIMEDIFF-TIME_LAG)
                    require((d['sec'],d['nsec'])==expected_time,f'S1a IMU time rec={rec}')
                    header_end=16+struct.unpack_from('<I',message,12)[0]
                    require(p[14:38]==message[header_end+104:header_end+128],f'S1a IMU angular rec={rec}')
                    require(p[38:62]==message[header_end+200:header_end+224],f'S1a IMU acceleration rec={rec}')
                    imu_ids.append(rec)
                    imu_values[rec]=(struct.unpack_from('<3d',message,header_end+104),struct.unpack_from('<3d',message,header_end+200))
                    imu_checked+=1
            elif stage==2:
                d=tf.decode_payload(stage,kind,p)
                sync_need_init=d['need_init'];init_out=None
                if d['first']:
                    gravity_wire=p[26:34];gravity_vector_wire=p[34:58]
                    require(gravity_vector_wire==initial_fields['gravity'],f'S1b gravity vector frame={frame}')
                    x,y,z=struct.unpack('<3d',initial_fields['gravity'])
                    require(gravity_wire==struct.pack('<d',math.sqrt(x*x+y*y+z*z)),f'S1b gravity norm frame={frame}')
                if d['added']:
                    require(d['added_first'] in imu_ids,f'S1b added_first IMU frame={frame}')
                    start=imu_ids.index(d['added_first']);added=imu_ids[start:start+d['added']]
                    require(start==len(initialization_recs),f'S1b added IMU is not the accepted prefix frame={frame}')
                    require(len(added)==d['added'],f'S1b added IMU length frame={frame}')
                    initialization_recs.extend(added)
                require(s1b<len(accepted) and d['lidar_rec']==accepted[s1b],f'S1b accepted prefix frame={frame}')
                require(struct.pack('<d',d['begin'])==struct.pack('<d',times[d['lidar_rec']]),f'S1b begin frame={frame}')
                require(d['trigger_rec']==last_rec,f'S1b trigger rec frame={frame}')
                trigger_checked+=1
                frames[frame]=[from_sec(d['end']),None];s1b+=1
                frame_points=clouds.pop(d['lidar_rec'])
                # src/li_initialization.cpp:319-328, sync_packages: seed double
                # end_time from the last f32 curvature, scan with >, then add
                # end_time / double(1000) to the original LiDAR begin time.
                require(bool(frame_points),'S1b accepted LiDAR has no points')
                end_time=float(struct.unpack_from('<f',frame_points,len(frame_points)-4)[0])
                for point in struct.iter_unpack('<5f',frame_points):
                    if point[4]>end_time:end_time=float(point[4])
                expected_end=times[d['lidar_rec']]+end_time/1000.0
                require(struct.pack('<d',d['end'])==struct.pack('<d',expected_end),f'S1b independent end time frame={frame}')
                end_checked+=1;frame_hash=tf.xxhash64(frame_points)
            elif stage==4 and kind==1:
                voxel_input=tf.decode_payload(stage,kind,p)
                matches=(voxel_input['n']==len(frame_points)//20 and voxel_input['hash']==frame_hash)
                empty_input=(voxel_input['n']==0 and voxel_input['hash']==tf.xxhash64(b''))
                copied=not sync_need_init or (init_out is not None and not init_out['need_init'])
                require(matches if copied else empty_input,f'S2b input differs from required S2a/empty frame={frame}')
                inlet_checked+=1
            elif stage==4 and kind==2:
                d=tf.decode_payload(stage,kind,p,voxel_input['n']);frames[frame][1]=d['n']
                if voxel_input['n']==len(frame_points)//20 and voxel_input['hash']==frame_hash:
                    expected=reconstruct_centroids(frame_points,d['assignment'],d['n'])
                    require(expected==p[4:4+20*d['n']],f'S2b reconstructed centroids frame={frame}')
                    centroids_checked+=1
            elif stage==5:
                d=tf.decode_payload(stage,kind,p)
                if kind==1:
                    require(d['recs']==initialization_recs,f'S3a IMU recs frame={frame}')
                    if init_first:
                        init_first=False;init_N=1
                        angular,acceleration=imu_values[initialization_recs[0]]
                        mean_acc=list(acceleration);mean_gyr=list(angular)
                    for rec in initialization_recs:
                        angular,acceleration=imu_values[rec]
                        mean_acc=[a+(v-a)/init_N for a,v in zip(mean_acc,acceleration)]
                        mean_gyr=[a+(v-a)/init_N for a,v in zip(mean_gyr,angular)]
                        init_N+=1
                else:
                    # src/IMU_Processing.h:25: #define MAX_INI_COUNT (100).
                    expected=struct.pack('<6dBiB',*mean_acc,*mean_gyr,init_first,init_N,not(init_N>100))
                    require(p==expected,f'S3a recomputed initialization frame={frame}')
                    init_out=d;s3a+=1
            elif stage==6:
                d=tf.decode_payload(stage,kind,p)
                if kind==1:
                    require(p[:24]==struct.pack('<3d',*mean_acc),f'S3b mean_acc frame={frame}')
                    require(p[24:32]==gravity_wire,f'S3b gravity norm frame={frame}')
                    require(p[296:320]==gravity_vector_wire,f'S3b gravity vector frame={frame}')
                    for name,start,count in [('pos',0,3),('vel',24,3),('omg',27,3),('acc',30,3),
                                             ('bg',36,3),('ba',39,3),('rot',3,9),
                                             ('offset_R_L_I',12,9),('offset_T_L_I',21,3)]:
                        require(p[32+8*start:32+8*(start+count)]==initial_fields[name],f'S3b initial {name} frame={frame}')
                    attitude_in=p
                else:
                    before=attitude_in[32:368];after=p[1:337]
                    require(before[:24]==after[:24] and before[96:240]==after[96:240] and before[264:]==after[264:],f'S3b unchanged state frame={frame}')
                    require(tf.xxhash64(p[337:7537])==struct.unpack_from('<Q',attitude_in,368)[0],f'S3b unchanged covariance frame={frame}')
                    if d['branch']==0:
                        require(after[24:96]==struct.pack('<9d',1,0,0,0,1,0,0,0,1),f'S3b identity rotation frame={frame}')
                    elif d['branch']==2:require(after[24:96]!=before[24:96],f'S3b Exp rotation frame={frame}')
                    attitude_out=after;s3b+=1
            elif stage==7:
                if kind==1:
                    map_input=tf.decode_payload(stage,kind,p)
                    require(p[:336]==attitude_out,f'S3c state frame={frame}')
                    require(p[340:340+20*map_input['n']]==frame_points,f'S3c S2a points frame={frame}')
                else:
                    d=tf.decode_payload(stage,kind,p,map_input['n'])
                    world_points.extend(point[:3] for point in d['points'])
                    require(d['created']==(len(world_points)>=init_map_size),f'S3c map threshold frame={frame}')
                    if d['created']:
                        summary,evicted=reconstruct_map(world_points,resolution)
                        require(d['first_pid']==0 and d['inserted']==len(world_points),f'S3c map insertion frame={frame}')
                        require(d['evicted']==evicted,f'S3c map evictions frame={frame}')
                        require(d['hash']==tf.xxhash64(summary),f'S3c map summary frame={frame}')
                        maps+=1
                    s3c+=1
        require(next(source,None) is None,'PLIN records missing from trace')
        require(not dump.read(1),'extra dump records')
    log=Path(log_path).read_text();m=re.search(r'records imu=(\d+) lidar=(\d+)',log)
    require(m is not None and s1a==sum(map(int,m.groups())),'S1a log total')
    require(reverse==[log.count('imu loop back'),log.count('lidar loop back')],'S1a loop back counts')
    require(empty==expected_empty,'S1a empty rec set')
    by_time={}
    for frame,(stamp,count) in frames.items():by_time.setdefault(stamp,[]).append((frame,count))
    used=set()
    for line in Path(frames_path).read_text().splitlines():
        sec,nsec,count=map(int,line.split());matches=by_time.get((sec,nsec),[])
        require(len(matches)==1,f'S2b output time matches {len(matches)} frames')
        frame,n=matches[0];require(frame not in used and n==count,f'S2b count frame={frame}')
        used.add(frame);s2b+=1
    for name,count in [('S1a',s1a),('S1a IMU time+angular+acceleration',imu_checked),
                       ('S2a dump+indices+xyz',s2a),('S1b prefix+time',s1b),
                       ('S1b trigger_rec',trigger_checked),('S1b independent end time',end_checked),
                       ('S2b input count+hash',inlet_checked),('S2b cloud_frames',s2b),
                       ('S2b reconstructed centroids',centroids_checked),('S3a IMU recs+recomputed values',s3a),
                       ('S3b input+unchanged state+covariance+branch',s3b),('S3c input+threshold',s3c),
                       ('S3c map insertion+evictions+summary',maps)]:
        print(f'{name}: {count}');require(count>0,f'zero comparisons: {name}')


if __name__=='__main__':
    try:
        if len(sys.argv)!=7:raise ValueError('usage: check_trace_sources.py trace.bin input.plin run.log preprocess.dump cloud_frames.txt canonical.yaml')
        check(*sys.argv[1:])
    except (ValueError,OSError,KeyError,struct.error,OverflowError) as e:
        print('sources: '+str(e),file=sys.stderr);sys.exit(1)
