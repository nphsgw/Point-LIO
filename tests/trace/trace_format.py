"""PLTRACE v6 streaming framing validator and canonical value readers.

Stage payload decoders are added with their corresponding implementation steps.
No external packages; xxHash64 seed is always zero.
"""
import argparse
import io
import struct
import sys

NONE = 0xffffffff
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
    def PW(self): return list(self.unpack('4f'))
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

def decode_payload(stage,kind,payload,input_n=None):
    """Decode the four implemented stages; reject surplus and missing fields."""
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
    else:raise ValueError('decoder not implemented')
    if f.read(1):raise ValueError('surplus stage payload')
    return d

def check(stream, *, hash_payloads=False):
    """Validate framing in bounded chunks, or read and hash one full payload at a time.

    hash_payloads is a measurement hook for step 2 (not exposed by the CLI). It does not assert any
    stage-specific payload/hash relationship (those readers come later).
    """
    header=read_header(stream); count=0; previous=-1
    last_frame=-1;pending_lidar=None;pending_voxel=None;voxel_done=False;next_rec=0
    while True:
        b=stream.read(18)
        if not b: raise ValueError('missing terminal record')
        if len(b)!=18: raise ValueError('truncated record header')
        stage,kind,call,frame,grp,length=struct.unpack('<BBIIII',b)
        if call<=previous: raise ValueError('call is not increasing')
        if header['mode']==0 and call!=previous+1:
            raise ValueError('full trace call is not contiguous from zero')
        previous=call
        if stage==255:
            if kind!=3 or frame!=NONE or grp!=NONE or length!=5: raise ValueError('invalid terminal framing')
            reason,total=struct.unpack('<BI',exact(stream,5))
            if reason>2 or (call==NONE and reason!=2): raise ValueError('invalid terminal reason/call')
            if total!=count: raise ValueError('terminal record count mismatch')
            if reason==0:
                if pending_lidar is not None:raise ValueError('S2a missing S1a before normal terminal')
                if pending_voxel is not None:raise ValueError('S2b IN missing OUT before normal terminal')
                if header['mode']==0 and last_frame>=0 and not voxel_done:raise ValueError('frame missing S2b')
            if stream.read(1): raise ValueError('bytes after terminal record')
            return header, count, reason
        if pending_lidar is not None and stage!=1:raise ValueError('S2a must be immediately followed by S1a')
        if pending_voxel is not None and (stage!=4 or kind!=2 or frame!=pending_voxel[0]):raise ValueError('S2b IN must be immediately followed by OUT')
        if stage not in range(1,16) or kind not in (1,2,3) or call==NONE:
            raise ValueError('invalid record framing')
        if header['mode']==1:
            if stage not in (6,9,10,11,12,13) or kind!=2 or length!=2:
                raise ValueError('invalid divergence stage/kind/length')
            r=Canonical(io.BytesIO(exact(stream,length)));r.B();r.B()
        elif stage<=4:
            payload=exact(stream,length)
            d=decode_payload(stage,kind,payload,pending_voxel[1] if pending_voxel else None)
            if grp!=NONE or (stage in (1,3) and frame!=NONE):raise ValueError('stage identifiers')
            if stage==2:
                if last_frame>=0 and not voxel_done:raise ValueError('previous frame missing S2b')
                if frame!=last_frame+1:raise ValueError('S1b frame sequence')
                if d['first']!=(frame==0):raise ValueError('S1b first-frame flag')
                last_frame=frame
                voxel_done=False
            elif stage==4:
                if frame!=last_frame or frame==NONE:raise ValueError('S2b frame')
                if kind==1:
                    if voxel_done:raise ValueError('duplicate S2b pair')
                    pending_voxel=(frame,d['n'])
                else:pending_voxel=None;voxel_done=True
            elif stage==3:pending_lidar=(d['rec'],d['n'])
            elif stage==1:
                if d['rec']!=next_rec:raise ValueError('S1a rec is not contiguous from zero')
                next_rec+=1
                if d['type']==1 and d['result'] in (0,2):
                    if pending_lidar is None or pending_lidar[0]!=d['rec'] or d['result']!=(2 if pending_lidar[1]==0 else 0):
                        raise ValueError('S1a/S2a rec/result pairing')
                elif pending_lidar is not None:raise ValueError('S1a/S2a pairing')
                pending_lidar=None
            if hash_payloads:xxhash64(payload)
        elif hash_payloads:
            xxhash64(exact(stream,length))
        else:
            while length:
                chunk=exact(stream,min(length,1024*1024)); length-=len(chunk)
        count+=1

if __name__=='__main__':
    parser=argparse.ArgumentParser(); parser.add_argument('command',choices=['check']); parser.add_argument('file')
    args=parser.parse_args()
    try:
        with open(args.file,'rb') as stream: check(stream)
    except (ValueError,OSError) as e:
        print('trace: '+str(e),file=sys.stderr); sys.exit(1)
