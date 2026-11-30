"""PLTRACE v6 streaming framing validator and canonical value readers.

Stage payload decoders are added with their corresponding implementation steps.
No external packages; xxHash64 seed is always zero.
"""
import argparse
import io
import math
import struct
import sys

NONE = 0xffffffff
STAGE_NAMES = (None, 'S1a', 'S1b', 'S2a', 'S2b', 'S3a', 'S3b', 'S3c',
               'S0', 'S4i', 'S5', 'S6', 'S4g', 'S7', 'S9', 'S8')
KIND_NAMES = (None, 'IN', 'OUT', 'EV')
_PW_FORMAT = '4f'
PW_SIZE = struct.calcsize('<' + _PW_FORMAT)
MASK = (1 << 64)-1
P1, P2, P3, P4, P5 = (11400714785074694791, 14029467366897019727,
                      1609587929392839161, 9650029242287828579, 2870177450012600261)

def _rot(x, n):
    x &= MASK
    return ((x << n) | (x >> (64-n))) & MASK

def _round(a, v):
    return _rot(a+v*P2, 31)*P1 & MASK

def xxhash64(data):
    size=len(data); pos=0
    if size >= 32:
        a,b,c,d=(P1+P2)&MASK,P2,0,(-P1)&MASK
        while pos+32 <= size:
            x=struct.unpack_from('<4Q',data,pos); pos+=32
            a,b,c,d=(_round(a,x[0]),_round(b,x[1]),_round(c,x[2]),_round(d,x[3]))
        h=(_rot(a,1)+_rot(b,7)+_rot(c,12)+_rot(d,18)) & MASK
        for v in (a,b,c,d): h=((h ^ _round(0,v))*P1+P4)&MASK
    else: h=P5
    h=(h+size)&MASK
    while pos+8 <= size:
        h=(_rot(h ^ _round(0,struct.unpack_from('<Q',data,pos)[0]),27)*P1+P4)&MASK
        pos+=8
    if pos+4 <= size:
        h=(_rot(h ^ ((struct.unpack_from('<I',data,pos)[0]*P1)&MASK),23)*P2+P3)&MASK
        pos+=4
    while pos<size:
        h=_rot(h ^ (data[pos]*P5 & MASK),11)*P1 & MASK; pos+=1
    h ^= h >> 33; h=h*P2 & MASK; h ^= h >> 29; h=h*P3 & MASK
    return h ^ (h >> 32)

def exact(stream, n):
    b=stream.read(n)
    if len(b)!=n: raise ValueError('truncated trace')
    return b


def record_location(stage, kind, call, frame, group):
    frame = '-' if frame == NONE else frame
    group = '-' if group == NONE else group
    return f'call={call} {STAGE_NAMES[stage]} {KIND_NAMES[kind]} frame={frame} group={group}'


class Canonical:
    def __init__(self, stream): self.stream=stream
    def unpack(self, fmt):
        return struct.unpack('<'+fmt,exact(self.stream,struct.calcsize('<'+fmt)))
    def STATE(self): return list(self.unpack('42d'))
    def COV(self):
        values=self.unpack('900d'); return [list(values[i:i+30]) for i in range(0,900,30)]
    def HX(self):
        n=self.unpack('I')[0]; return [list(self.unpack('12d')) for _ in range(n)]
    def Z(self):
        n=self.unpack('I')[0]; return [self.unpack('d')[0] for _ in range(n)]
    def PL(self): return list(self.unpack('5f'))
    def PW(self): return list(self.unpack(_PW_FORMAT))
    def NEAR(self):
        n=self.unpack('B')[0]
        if n>5: raise ValueError('NEAR count exceeds 5')
        return list(self.unpack(str(n)+'I'))
    def CELL(self):
        v=self.unpack('iiiI'); return list(v[:3]),v[3]
    def H(self): return self.unpack('Q')[0]
    def PQ(self): return list(self.unpack('3f'))
    def B(self):
        v=self.unpack('B')[0]
        if v>1: raise ValueError('invalid boolean')
        return bool(v)
    def V3(self): return list(self.unpack('3d'))

def _string(r):
    n=r.unpack('I')[0]
    # Decode incrementally so malformed lengths cannot allocate multiple GB.
    import codecs
    decoder=codecs.getincrementaldecoder('utf-8')('strict'); parts=[]
    try:
        while n:
            chunk=exact(r.stream,min(n,65536)); n-=len(chunk)
            parts.append(decoder.decode(chunk,final=n==0))
        s=''.join(parts)
    except UnicodeDecodeError as e: raise ValueError('invalid UTF-8') from e
    if s.endswith('\n'): raise ValueError('trace string has trailing newline')
    return s

def _hex(s,n): return len(s)==n and all(c in '0123456789abcdef' for c in s)

def read_header(stream):
    r=Canonical(stream)
    if exact(stream,8)!=b'PLTRACE\0': raise ValueError('bad magic')
    if r.unpack('I')[0]!=6: raise ValueError('unsupported trace version')
    mode,writer=r.unpack('BB')
    if mode>1 or writer>1: raise ValueError('invalid mode or writer')
    commit=_string(r); dirty=r.B()
    names=('build','compiler','image','threads','cpu')
    h=dict(zip(names,(_string(r) for _ in names)))
    if not _hex(commit,40): raise ValueError('invalid commit')
    if h['build']!=('V0' if writer==0 else 'release'): raise ValueError('invalid build')
    if not h['image'].startswith('sha256:') or not _hex(h['image'][7:],64): raise ValueError('invalid image ID')
    h['config_sha256']=exact(stream,32).hex(); h['input_sha256']=exact(stream,32).hex()
    interval,first=r.unpack('II')
    if interval not in (1,64) or first!=100: raise ValueError('invalid thinning rule')
    h.update(mode=mode,writer=writer,commit=commit,dirty=dirty,interval=interval,first=first)
    return h

def s7_failure(points):
    # Furthest progress wins, including mixtures of rejected point kinds.
    if any(p.get('plane',False) for p in points):return 3
    if any(p['fitted'] for p in points):return 2
    return 1

def decode_payload(stage,kind,payload,input_n=None,*,s7_pw_bytes=False):
    """Decode S1a through S9 and reject surplus or missing fields.

    With s7_pw_bytes, S7 OUT returns 'pw_bytes' in place of decoded 'points'.
    """
    f=io.BytesIO(payload);r=Canonical(f);d={}
    def u():return r.unpack('I')[0]
    if stage==1:
        if kind!=3:raise ValueError('S1a must be EV')
        d['rec']=u();d['type'],d['result']=r.unpack('BB')
        if d['rec']==NONE:raise ValueError('S1a rec is NONE')
        if d['type']>1 or d['result']>2:raise ValueError('S1a type/result')
        if d['type']==0 and d['result']==2:raise ValueError('IMU cannot be discarded as empty')
        if d['type']==0 and d['result']==0:
            d['sec'],d['nsec']=r.unpack('II');d['angular']=r.V3();d['acceleration']=r.V3()
            if d['nsec']>=10**9:raise ValueError('IMU nsec out of range')
    elif stage==2:
        if kind!=3:raise ValueError('S1b must be EV')
        d['lidar_rec']=u();d['trigger_rec']=u();d['begin'],d['end']=r.unpack('dd')
        if d['lidar_rec']==NONE or d['trigger_rec']==NONE or d['lidar_rec']>d['trigger_rec']:
            raise ValueError('S1b lidar/trigger identifiers')
        d['need_init']=r.B();d['first']=r.B()
        if d['first']:d['gravity_norm']=r.unpack('d')[0];d['gravity']=r.V3()
        d['added']=u()
        if d['added']:d['added_first']=u()
        d['last'],d['next'],d['front'],d['count']=r.unpack('4I')
        if (d['count']==0)!=(d['front']==NONE):raise ValueError('S1b queue front/count')
        if d['added'] and d['added_first']==NONE:raise ValueError('S1b added IMU front is NONE')
        if d['added'] and not d['need_init']:raise ValueError('S1b appended IMU outside initialization')
    elif stage==3:
        if kind!=2:raise ValueError('S2a must be OUT')
        d['rec']=u();d['n']=u()
        if d['n']>(len(payload)-8)//24:raise ValueError('S2a count/length')
        d['points']=[r.PL() for _ in range(d['n'])];d['indices']=[u() for _ in range(d['n'])]
    elif stage==4:
        if kind==1:d['n']=u();d['hash']=r.H()
        elif kind==2:
            if input_n is None:raise ValueError('S2b OUT without IN')
            d['n']=u()
            if d['n']>len(payload)//20:raise ValueError('S2b point count/length')
            d['points']=[r.PL() for _ in range(d['n'])];count=u()
            if count>len(payload)//4:raise ValueError('S2b time count/length')
            d['times']=[u() for _ in range(count)]
            if input_n>(len(payload)-f.tell())//4:raise ValueError('S2b assignment count/length')
            d['assignment']=[u() for _ in range(input_n)]
            if any(a!=NONE and a>=d['n'] for a in d['assignment']):raise ValueError('S2b assignment range')
            if {a for a in d['assignment'] if a!=NONE}!=set(range(d['n'])):
                raise ValueError('S2b output has no assigned input')
            # include/common_lib.h:140-164, time_compressing: compare adjacent
            # f32 curvature values with >, counting each group; empty => [1].
            curvature=[point[4] for point in d['points']]
            groups=[];j=0
            for a,b in zip(curvature,curvature[1:]):
                if not a<=b:raise ValueError('S2b curvature is not nondecreasing')
                j+=1
                if b>a:groups.append(j);j=0
            groups.append(j+1)
            if d['times']!=groups:raise ValueError('S2b time_seq differs from curvature groups')
        else:raise ValueError('S2b kind')
    elif stage==5:
        if kind==1:
            d['first']=r.B();d['N']=r.unpack('i')[0];d['mean_acc']=r.V3();d['mean_gyr']=r.V3();d['m']=u()
            if d['m']>(len(payload)-f.tell())//4:raise ValueError('S3a IMU count/length')
            d['recs']=[u() for _ in range(d['m'])]
            if NONE in d['recs']:raise ValueError('S3a rec is NONE')
        elif kind==2:
            d['mean_acc']=r.V3();d['mean_gyr']=r.V3();d['first']=r.B();d['N']=r.unpack('i')[0];d['need_init']=r.B()
        else:raise ValueError('S3a kind')
    elif stage==6:
        if kind==1:
            d['mean_acc']=r.V3();d['gravity_norm']=r.unpack('d')[0];d['state']=r.STATE();d['cov_hash']=r.H()
        elif kind==2:
            d['branch']=r.unpack('B')[0]
            if d['branch']>2:raise ValueError('S3b branch')
            d['state']=r.STATE();d['cov']=r.COV();d['state_bad']=r.B();d['cov_bad']=r.B()
            if d['state_bad']!=any(not math.isfinite(x) for x in d['state']) or d['cov_bad']!=any(not math.isfinite(x) for row in d['cov'] for x in row):
                raise ValueError('S3b nonfinite flags disagree')
        else:raise ValueError('S3b kind')
    elif stage==7:
        if kind==1:
            d['state']=r.STATE();d['n']=u()
            if d['n']>(len(payload)-f.tell()-4)//20:raise ValueError('S3c point count/length')
            d['points']=[r.PL() for _ in range(d['n'])];d['accumulated']=u()
        elif kind==2:
            if input_n is None:raise ValueError('S3c OUT without IN')
            if input_n>(len(payload)-1)//16:raise ValueError('S3c PW count/length')
            d['points']=[r.PW() for _ in range(input_n)];d['created']=r.B()
            if d['created']:
                d['first_pid']=u();d['inserted']=u();n=u()
                if n>(len(payload)-f.tell()-8)//16:raise ValueError('S3c eviction count/length')
                d['evicted']=[r.CELL() for _ in range(n)];d['hash']=r.H()
        else:raise ValueError('S3c kind')
    elif stage in range(8,13):
        if kind not in (1,2):raise ValueError('group stage kind')
        def queue():
            d['last'],d['next'],d['front'],d['count']=r.unpack('4I')
            if (d['count']==0)!=(d['front']==NONE):raise ValueError('group queue front/count')
        if stage==8:
            if kind==1:
                d['first']=r.B();d['idx'],d['k']=r.unpack('ii')
                d['current'],d['predict_last'],d['update_last']=r.unpack('3d')
                queue()
            else:
                queue();d['predict_last'],d['update_last']=r.unpack('2d')
        elif kind==1:
            d['state_hash']=r.H();d['cov_hash']=r.H()
            if stage in (9,12):
                d['predict_last']=r.unpack('d')[0]
                if stage==9:d['imu_rec']=u();d['imu_time']=r.unpack('d')[0]
                else:d['current']=r.unpack('d')[0];queue()
            elif stage==10:
                cov_start=f.tell();d['cov']=r.COV()
                if d['cov_hash']!=xxhash64(payload[cov_start:cov_start+7200]):raise ValueError('cov hash mismatch')
                d['imu_rec']=u();d['imu_time'],d['update_last']=r.unpack('2d')
            else:d['angular']=r.V3();d['acceleration']=r.V3()
        else:
            if stage==11:
                d['saturation']=[r.B() for _ in range(6)];d['z']=list(r.unpack('6d'))
            else:
                d['dt']=r.unpack('d')[0]
                d['update_last' if stage==10 else 'predict_last']=r.unpack('d')[0]
                if stage==10 and not d['dt']>0:raise ValueError('S5 dt_cov must be positive')
            state_start=f.tell()
            d['state']=r.STATE();d['state_hash']=r.H();d['cov_hash']=r.H()
            if d['state_hash']!=xxhash64(payload[state_start:state_start+336]):raise ValueError('state hash mismatch')
            if stage in (10,11):
                cov_start=f.tell();d['cov']=r.COV()
                if d['cov_hash']!=xxhash64(payload[cov_start:cov_start+7200]):raise ValueError('cov hash mismatch')
            d['state_bad']=r.B();d['cov_bad']=r.B()
            if d['state_bad']!=any(not math.isfinite(x) for x in d['state']):raise ValueError('prediction nonfinite state flags disagree')
            if 'cov' in d and d['cov_bad']!=any(not math.isfinite(x) for row in d['cov'] for x in row):raise ValueError('prediction nonfinite covariance flags disagree')
    elif stage==13:
        if kind==1:
            d['s7']=u();d['state_hash']=r.H();d['cov_hash']=r.H();d['selected']=r.B()
            if d['selected']:
                start=f.tell();d['cov']=r.COV()
                if d['cov_hash']!=xxhash64(payload[start:start+7200]):raise ValueError('cov hash mismatch')
            d['idx'],d['k']=r.unpack('ii');d['n']=u();d['points_hash']=r.H();d['first']=r.B()
            if d['first']:d['map_hash']=r.H()
        elif kind==2:
            if input_n is None:raise ValueError('S7 OUT without IN')
            d['selected']=r.B();d['valid']=r.B();d['branch']=r.unpack('B')[0];d['effective']=u()
            if input_n>(len(payload)-f.tell())//18:raise ValueError('S7 point count/length')
            details=[]
            for _ in range(input_n):
                p=dict(query=r.PQ(),near=r.NEAR());p['distances']=list(r.unpack('d'*len(p['near'])))
                p['has_next']=r.B()
                if p['has_next']:p['next_distance']=r.unpack('d')[0]
                p['has_outside']=r.B()
                if p['has_outside']:p['outside_distance']=r.unpack('d')[0]
                p['fitted']=r.B()
                if p['fitted']:
                    p['plane']=r.B();p['pabcd']=list(r.unpack('4f'));p['residual']=r.unpack('f')[0]
                    if p['plane']:p['pd2']=r.unpack('f')[0]
                p['accepted']=r.B()
                if p['fitted']!=(len(p['near'])==5):raise ValueError('S7 fitted/near mismatch')
                if p['accepted'] and not p.get('plane',False):raise ValueError('S7 accepted without plane')
                if p['has_next'] and len(p['near'])!=5:raise ValueError('S7 next candidate requires five neighbors')
                if any(not a<=b for a,b in zip(p['distances'],p['distances'][1:])):raise ValueError('S7 neighbor distances are not ascending')
                if any(a==b and pa>pb for a,b,pa,pb in zip(p['distances'],p['distances'][1:],p['near'],p['near'][1:])):raise ValueError('S7 equal-distance pid order')
                if any(not distance<25.0 for distance in p['distances']):raise ValueError('S7 neighbor distance outside range')
                if p['has_next'] and not p['next_distance']<25.0:raise ValueError('S7 next candidate distance outside range')
                if p['has_next'] and not p['next_distance']>=p['distances'][-1]:raise ValueError('S7 next distance precedes neighbors')
                if p['has_outside'] and not p['outside_distance']>=25.0:raise ValueError('S7 outside distance below range')
                details.append(p)
            d['details']=details
            if s7_pw_bytes:
                d['pw_bytes']=exact(f,input_n*PW_SIZE)
            else:
                d['points']=[r.PW() for _ in range(input_n)]
            start=f.tell();d['state']=r.STATE();d['state_hash']=r.H();d['cov_hash']=r.H()
            if d['state_hash']!=xxhash64(payload[start:start+336]):raise ValueError('state hash mismatch')
            d['state_bad']=r.B();d['cov_bad']=r.B()
            if d['state_bad']!=any(not math.isfinite(x) for x in d['state']):raise ValueError('S7 nonfinite state flags disagree')
            if d['selected']:
                start=f.tell();d['cov']=r.COV()
                if d['cov_hash']!=xxhash64(payload[start:start+7200]):raise ValueError('cov hash mismatch')
                if d['cov_bad']!=any(not math.isfinite(x) for row in d['cov'] for x in row):raise ValueError('S7 nonfinite covariance flags disagree')
                d['z']=r.Z();d['hx']=r.HX()
                expected=d['effective'] if d['valid'] else 0
                if len(d['z'])!=expected or len(d['hx'])!=expected:raise ValueError('S7 Z/HX row count')
            if d['effective']!=sum(p['accepted'] for p in details):raise ValueError('S7 effective/accepted mismatch')
            if d['valid']!=(d['effective']>0):raise ValueError('S7 valid/effective mismatch')
            if d['branch']!=((1 if d['effective']>=30 else 0) if d['valid'] else 2):raise ValueError('S7 branch/valid/effective mismatch')
        else:raise ValueError('S7 kind')
    elif stage==14:
        if kind!=3:raise ValueError('S9 must be EV')
        d['state_hash']=r.H();d['time']=r.unpack('d')[0];d['sec'],d['nsec']=r.unpack('II')
        d['pos']=r.V3();d['q']=list(r.unpack('4d'));d['branch']=r.unpack('B')[0]
        if d['nsec']>=10**9:raise ValueError('S9 nsec out of range')
        if d['branch']>3:raise ValueError('S9 branch')
    elif stage==15:
        if kind==1:
            d['called']=r.B()
            if d['called']:
                d['n']=u();d['points_hash']=r.H();d['near_hash']=r.H()
                if d['n']<=4 or d['n']==NONE:raise ValueError('S8 called point count')
        elif kind==2:
            if input_n is None:raise ValueError('S8 OUT without IN')
            n=u()
            if n>(len(payload)-f.tell()-16)//4:raise ValueError('S8 insertion count/length')
            d['indices']=[u() for _ in range(n)]
            if any(i>=input_n for i in d['indices']) or any(a>=b for a,b in zip(d['indices'],d['indices'][1:])):
                raise ValueError('S8 insertion indices')
            d['first_pid']=u()
            if d['first_pid']+n>NONE:raise ValueError('S8 pid range')
            n=u()
            if n>(len(payload)-f.tell()-8)//16:raise ValueError('S8 eviction count/length')
            d['evicted']=[r.CELL() for _ in range(n)];d['hash']=r.H()
        else:raise ValueError('S8 kind')
    else:raise ValueError('decoder not implemented')
    if f.read(1):raise ValueError('surplus stage payload')
    return d

def check(stream, *, hash_payloads=False, on_header=None, on_record=None, verify_bl017=False):
    """Validate records and optionally verify the location of a full-trace BL-017 stop."""
    header=read_header(stream);count=0;previous=-1;next_rec=0
    if on_header is not None:on_header(header)
    last_frame=-1;pending_lidar=None;pending_pair=None
    accepted_lidar=[];lidar_cursor=0
    total_added=0;continuity=struct.pack('<Bi6d',1,1,*([0]*6))
    need_init=True
    attitude_seen=False;map_created=False;map_points=0;divergence_s3b=0;divergence_later=False
    frame_open=False
    group=-1;group_phase=None;group_times=[];group_idx=-1;first_group=True
    cov_update_last=None;cov_due=False
    next_s7=0;s7_counts={};group_inlet=None
    tail_phase=0
    closed=True;phase=0;voxel_n=None
    a_expected=a_done=b_expected=b_done=c_expected=c_done=False

    def record_error(message):
        return ValueError(f'{record_location(stage, kind, call, frame, grp)}: {message}')

    def decode_record(input_n):
        try:
            payload = exact(stream, length)
            data = decode_payload(stage, kind, payload, input_n, s7_pw_bytes=on_record is not None)
        except ValueError as exc:
            raise record_error(exc) from exc
        return payload, data

    def group_finished():
        return group_phase=='done'

    def enters_groups():
        return map_created and not b_done and not c_done and not need_init

    def finish_frame(check_groups=True,check_tail=True):
        if last_frame<0 or not frame_open:return
        if a_expected!=a_done:raise ValueError('frame missing S3a')
        if voxel_n is None:raise ValueError('frame missing S2b / order')
        if b_expected!=b_done:raise ValueError('frame missing S3b')
        if c_expected!=c_done:raise ValueError('frame missing S3c')
        groups_expected=enters_groups()
        if groups_expected and voxel_n==0:
            raise ValueError(f'call={call} frame={last_frame}: empty S2b output requires BL-017 stop before S0')
        if check_groups:
            if group_phase is not None and not group_finished():raise ValueError('incomplete group stage order')
            expected=len(group_times) if groups_expected else 0
            if group+1!=expected:raise ValueError('frame group count mismatch')
            if check_tail and groups_expected and tail_phase not in (2,3):raise ValueError('frame missing S9 / S8')

    while True:
        b=stream.read(18)
        if not b:raise ValueError('missing terminal record')
        if len(b)!=18:raise ValueError('truncated record header')
        stage,kind,call,frame,grp,length=struct.unpack('<BBIIII',b)
        if call<=previous:raise ValueError('call is not increasing')
        if header['mode']==0 and call!=previous+1:raise ValueError('full trace call is not contiguous from zero')
        previous=call
        if stage==255:
            if kind!=3 or frame!=NONE or grp!=NONE or length!=5:raise ValueError('invalid terminal framing')
            reason,total=struct.unpack('<BI',exact(stream,5))
            if reason>2 or (call==NONE and reason!=2):raise ValueError('invalid terminal reason/call')
            if total!=count:raise ValueError('terminal record count mismatch')
            if verify_bl017 and header['mode']==0 and reason==1:
                # Phase 2 starts at S2b OUT. A later group or reception closes
                # the initialization stages, and an open pair has no OUT yet.
                if closed or phase!=2 or pending_pair is not None or not enters_groups() or voxel_n!=0:
                    raise ValueError(f'call={call}: terminal reason 1 requires BL-017 stop after empty S2b OUT before S0')
            if reason==0:
                if pending_lidar is not None:raise ValueError('S2a missing S1a before normal terminal')
                if pending_pair is not None:raise ValueError('IN missing OUT before normal terminal')
                if header['mode']==0:finish_frame()
            if stream.read(1):raise ValueError('bytes after terminal record')
            return header,count,reason
        if stage not in range(1,16) or kind not in (1,2,3) or call==NONE:raise ValueError('invalid record framing')
        if header['mode']==1:
            if stage not in (6,9,10,11,12,13) or kind!=2 or length!=2:raise ValueError('invalid divergence stage/kind/length')
            try:
                payload=exact(stream,length)
                r=Canonical(io.BytesIO(payload));d={'state_bad':r.B(),'cov_bad':r.B()}
            except ValueError as exc:
                raise record_error(exc) from exc
            if stage==6:
                if grp!=NONE or frame==NONE:raise ValueError('S3b divergence identifiers')
                if divergence_later:raise ValueError('S3b divergence order')
                divergence_s3b+=1
                if divergence_s3b>1:raise ValueError('duplicate S3b OUT')
            else:
                divergence_later=True
                if divergence_s3b==0:raise ValueError('S3b divergence order: missing S3b before divergence stages')
                if frame==NONE or grp==NONE:raise ValueError('divergence group identifiers')
        else:
            # Only full records carry the times needed for this branch test.
            if pending_pair is None and group_phase=='cov' and (stage,kind)!=(11,1):raise ValueError('S6 must immediately follow S5')
            if stage in (14,15) and group_phase is None:finish_frame(check_groups=False)
            if stage in (14,15) and grp!=NONE:raise ValueError('frame stage has group identifier')
            if stage in (14,15) and not group_finished():raise ValueError('frame stage before group completed')
            if stage in (14,15):finish_frame(check_tail=False)
            if 8<=stage<=13 and tail_phase:raise ValueError('group stage after frame tail')
            if pending_pair is None:
                if 8<=stage<=13 and group_phase=='imu' and ((stage,kind)==(10,1))!=cov_due:raise ValueError('S5 presence disagrees with dt_cov')
            if pending_lidar is not None and stage!=1:raise ValueError('S2a must be immediately followed by S1a')
            if pending_pair is not None and (stage!=pending_pair[0] or kind!=2 or frame!=last_frame):
                raise ValueError('IN must be immediately followed by same-frame OUT')
            if stage in (1,2,3) or stage>=8:
                if stage<8:finish_frame()
                elif group_phase is None:finish_frame(check_groups=False)
                if stage>=8 and not frame_open:raise ValueError('group stage outside frame')
                if stage>=8 and frame_open and (not map_created or c_done):
                    raise ValueError('initialization frame cannot enter stage >=8')
                if stage in (1,2,3):frame_open=False
                closed=True
            if stage<=7:
                payload,d=decode_record(pending_pair[1] if pending_pair else None)
                if grp!=NONE or (stage in (1,3) and frame!=NONE):raise ValueError('stage identifiers')
                if stage not in (1,2,3) and (frame!=last_frame or frame==NONE or closed):raise ValueError('stage frame / order')
                if stage==1:
                    if d['rec']!=next_rec:raise ValueError('S1a rec is not contiguous from zero')
                    next_rec+=1
                    if d['type']==1 and d['result'] in (0,2):
                        if pending_lidar is None or pending_lidar[0]!=d['rec'] or d['result']!=(2 if pending_lidar[1]==0 else 0):
                            raise record_error('S1a/S2a rec/result pairing')
                    elif pending_lidar is not None:raise ValueError('S1a/S2a pairing')
                    if d['type']==1 and d['result']==0:accepted_lidar.append(d['rec'])
                    pending_lidar=None
                elif stage==3:
                    if d['rec']!=next_rec:
                        raise record_error(f'S2a rec {d["rec"]} differs from input rec {next_rec}')
                    pending_lidar=(d['rec'],d['n'])
                elif stage==2:
                    if frame!=last_frame+1:raise ValueError('S1b frame sequence')
                    if d['first']!=(frame==0):raise ValueError('S1b first-frame flag')
                    if d['need_init']!=need_init:raise ValueError('S1b need_init transition')
                    if next_rec==0 or d['trigger_rec']!=next_rec-1:raise ValueError('S1b trigger_rec differs from last S1a')
                    if lidar_cursor>=len(accepted_lidar) or d['lidar_rec']!=accepted_lidar[lidar_cursor]:
                        raise record_error('S1b lidar_rec is not the accepted LiDAR prefix')
                    lidar_cursor+=1;last_frame=frame;closed=False;phase=0;voxel_n=None
                    frame_open=True;group=-1;group_phase=None;group_times=[];group_idx=-1
                    tail_phase=0
                    total_added+=d['added'];a_expected=d['need_init'] and total_added>0;a_done=False
                    b_expected=b_done=c_done=False
                    c_expected=attitude_seen and not d['need_init'] and not map_created
                elif stage==5:
                    if kind==1:
                        if phase!=0 or not a_expected or a_done:raise ValueError('S3a presence / order')
                        if payload[:53]!=continuity:raise record_error('S3a continuity')
                        if d['m']!=total_added:raise record_error('S3a cumulative IMU count')
                        pending_pair=(stage,None)
                    else:
                        if pending_pair is None:raise ValueError('S3a OUT without IN')
                        pending_pair=None;a_done=True;phase=1
                        need_init=d['need_init']
                        continuity=payload[48:53]+payload[:48];b_expected=not d['need_init']
                elif stage==4:
                    if kind==1:
                        if phase not in (0,1) or voxel_n is not None:raise ValueError('duplicate S2b pair / order')
                        if a_expected!=a_done:raise ValueError('S3a missing before S2b')
                        pending_pair=(stage,d['n'])
                    else:
                        if pending_pair is None:raise ValueError('S2b OUT without IN')
                        pending_pair=None;phase=2;group_times=d['times'];voxel_n=d['n']
                elif stage==6:
                    if kind==1:
                        if phase!=2 or not b_expected or b_done or attitude_seen:raise ValueError('S3b presence / order')
                        pending_pair=(stage,None)
                    else:
                        if pending_pair is None:raise ValueError('S3b OUT without IN')
                        pending_pair=None;b_done=True;attitude_seen=True;phase=3;c_expected=not map_created
                elif stage==7:
                    if kind==1:
                        if phase not in (2,3) or not c_expected or c_done or b_expected!=b_done:raise ValueError('S3c presence / order')
                        if d['accumulated']!=map_points:raise record_error('S3c accumulated point count')
                        pending_pair=(stage,d['n']);map_points+=d['n']
                    else:
                        if pending_pair is None:raise ValueError('S3c OUT without IN')
                        pending_pair=None;c_done=True;phase=4
                        if d['created']:
                            if map_created or d['first_pid']!=0 or d['inserted']!=map_points:raise ValueError('S3c insertion count / first pid')
                            map_created=True
                if hash_payloads:xxhash64(payload)
            elif stage<=13:
                payload,d=decode_record(pending_pair[1]['n'] if stage==13 and pending_pair else None)
                if frame!=last_frame or frame==NONE or grp==NONE:raise ValueError('group identifiers')
                if kind==1:
                    if pending_pair is not None:raise ValueError('group IN while pending')
                    if stage==8:
                        if (group_phase is not None and not group_finished()) or grp!=group+1 or grp>=len(group_times):raise ValueError('S0 group order')
                        if d['k']!=grp:raise ValueError('S0 k/group mismatch')
                        if d['idx']!=group_idx:raise ValueError('S0 idx differs from preceding group sizes')
                        if d['first']!=first_group:raise ValueError('S0 first flag differs from first group')
                        first_group=False;group_idx+=group_times[grp]
                        group=grp;group_phase='s0';group_inlet=d
                    elif grp!=group:raise ValueError('group identifier changed')
                    elif stage==9:
                        if group_phase not in ('ready','imu','updated'):raise ValueError('S4i order')
                        # Missing S4i calls require J1; only recorded calls can be bounded here.
                        if not d['imu_time']<group_inlet['current']:raise record_error('S4i IMU time must precede group time')
                    elif stage==10:
                        if group_phase!='imu':raise ValueError('S5 order')
                    elif stage==11:
                        if group_phase!='cov':raise ValueError('S6 order')
                    elif stage==12:
                        if group_phase not in ('ready','imu','updated'):raise ValueError('S4g order')
                    elif stage==13:
                        if group_phase!='predicted':raise ValueError('S7 must immediately follow S4g')
                        if (d['idx'],d['k'],d['n'])!=(group_inlet['idx'],group_inlet['k'],group_times[group]):
                            raise record_error('S7 idx/k/n differs from S0/time_seq')
                        if d['first']!=(group==0):raise record_error('S7 first/map hash presence')
                        if d['s7']!=next_s7:raise ValueError('S7 counter not contiguous from zero')
                        next_s7+=1
                    pending_pair=(stage,d)
                else:
                    if pending_pair is None:raise ValueError('group OUT without IN')
                    if grp!=group:raise ValueError('group identifier changed')
                    inlet=pending_pair[1]
                    if stage in (9,10,12):
                        last_key='update_last' if stage==10 else 'predict_last'
                        target=inlet['current'] if stage==12 else inlet['imu_time']
                        # Compare canonical f64 bytes: no tolerance, including signed zero.
                        if struct.pack('<d',d[last_key])!=struct.pack('<d',target):raise record_error(f'S{stage} pair {last_key} mismatch')
                        if struct.pack('<d',d['dt'])!=struct.pack('<d',target-inlet[last_key]):raise record_error(f'S{stage} pair dt mismatch')
                    if stage==13:
                        if d['selected']!=inlet['selected']:raise ValueError('S7 IN/OUT covariance selection mismatch')
                        key=('branch',d['branch']) if d['valid'] else ('failure',s7_failure(d['details']))
                        rank=s7_counts.get(key,0);s7_counts[key]=rank+1
                        selected=inlet['first'] or group==len(group_times)-1 or inlet['s7']%header['interval']==0 or rank<header['first']
                        if inlet['selected']!=selected:raise ValueError('S7 covariance thinning rule mismatch')
                    if stage==8:cov_update_last=d['update_last']
                    elif stage==9:cov_due=inlet['imu_time']-cov_update_last>0.0
                    elif stage==10:cov_update_last=d['update_last']
                    pending_pair=None
                    group_phase={8:'ready',9:'imu',10:'cov',11:'updated',12:'predicted',13:'done'}[stage]
                if hash_payloads:xxhash64(payload)
            else:
                if frame!=last_frame or frame==NONE:raise ValueError('frame tail identifier')
                payload,d=decode_record(pending_pair[1] if pending_pair else None)
                if stage==14:
                    if tail_phase!=0:raise ValueError('S9 order / duplicate')
                    tail_phase=1
                elif kind==1:
                    if tail_phase==0:raise ValueError('S8 before S9')
                    if tail_phase!=1:raise ValueError('S8 order / duplicate')
                    n=sum(group_times)
                    if d['called']!=(n>4) or (d['called'] and d['n']!=n):raise ValueError('S8 count / called differs from frame points')
                    tail_phase=2
                    if d['called']:pending_pair=(stage,d['n'])
                elif pending_pair is None:raise ValueError('S8 OUT without IN')
                else:pending_pair=None;tail_phase=3
                if hash_payloads:xxhash64(payload)
        if on_record is not None:on_record(stage,kind,call,frame,grp,payload,d)
        count+=1

if __name__=='__main__':
    parser=argparse.ArgumentParser(); parser.add_argument('command',choices=['check']); parser.add_argument('file')
    args=parser.parse_args()
    try:
        with open(args.file,'rb') as stream: check(stream, verify_bl017=True)
    except (ValueError,OSError) as e:
        print('trace: '+str(e),file=sys.stderr); sys.exit(1)
