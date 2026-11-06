"""Compare S1a/S2a/S1b/S2b against independent PLIN, dump and output sources."""
import io
import math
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


def check(trace_path,input_path,log_path,dump_path,frames_path):
    with open(trace_path,'rb') as f:tf.check(f)
    source=iter(plin(input_path));accepted=[];times={};s1a=0;s2a=0;s1b=0;s2b=0
    reverse=[0,0];empty=set();expected_empty=set();pending=None;frames={}
    clouds={};frame_points=None;voxel_input=None;imu_checked=0;centroids_checked=0
    last_rec=tf.NONE;trigger_checked=0;end_checked=0;inlet_checked=0;frame_hash=None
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
                    imu_checked+=1
            elif stage==2:
                d=tf.decode_payload(stage,kind,p)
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
                require(matches or empty_input,f'S2b input is neither S2a nor empty frame={frame}')
                inlet_checked+=1
            elif stage==4 and kind==2:
                d=tf.decode_payload(stage,kind,p,voxel_input['n']);frames[frame][1]=d['n']
                if voxel_input['n']==len(frame_points)//20 and voxel_input['hash']==frame_hash:
                    expected=reconstruct_centroids(frame_points,d['assignment'],d['n'])
                    require(expected==p[4:4+20*d['n']],f'S2b reconstructed centroids frame={frame}')
                    centroids_checked+=1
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
                       ('S2b reconstructed centroids',centroids_checked)]:
        print(f'{name}: {count}');require(count>0,f'zero comparisons: {name}')


if __name__=='__main__':
    try:
        if len(sys.argv)!=6:raise ValueError('usage: check_trace_sources.py trace.bin input.plin run.log preprocess.dump cloud_frames.txt')
        check(*sys.argv[1:])
    except (ValueError,OSError,KeyError,struct.error) as e:
        print('sources: '+str(e),file=sys.stderr);sys.exit(1)
