"""Independent wire-format expectations; C++ fixtures explicitly selected by --fixtures."""
import argparse
import io
import os
from pathlib import Path
import struct
import unittest
import subprocess
import sys
import re
import tempfile
import contextlib
import make_trace_inputs as inputs
import trace_format as tf
import check_trace_sources as sources

# https://github.com/Cyan4973/xxHash/blob/v0.8.2/tests/sanity_test_vectors.h
# v0.8.2 bbb27a5efb85b92a0486cf361a8635715a53f6ba, lines
# 8357,8359,8367,8391,8421,8483,8485,8557. Input generator: cli/xsum_sanity_check.c:46-56.
VECTORS = [(0, 0xEF46DB3751D8E999), (1, 0xE934A84ADB052768),
           (5, 0x9B046FB1397F09A5), (17, 0x0D39A2D051A30C2C),
           (32, 0x18B216492BB44B70), (64, 0xEF558F8ACAC2B5CD), (63, 0xA9EFBE0FA0F3F4E7),
           (100, 0x4BFE019CD91D9EA4)]
NONE = 0xffffffff

def string(s):
    b = s.encode(); return struct.pack('<I', len(b)) + b

def header(mode=0):
    return (b'PLTRACE\0' + struct.pack('<I', 6) + bytes((mode,0)) + string('a'*40)
            + b'\0' + string('V0') + string('g++ test') + string('sha256:'+'b'*64)
            + string('1') + string('test CPU') + bytes.fromhex('c'*64+'d'*64)
            + struct.pack('<II', 64, 100))

def record(stage=255, kind=3, call=0, frame=NONE, grp=NONE, payload=b'\0'+bytes(4)):
    return struct.pack('<BBIIII', stage, kind, call, frame, grp, len(payload)) + payload

class HashTests(unittest.TestCase):
    def test_reference(self):
        gen = 2654435761; b = bytearray()
        for _ in range(100):
            b.append(gen >> 56); gen = gen * 11400714785074694797 & ((1 << 64)-1)
        for n, expected in VECTORS:
            with self.subTest(length=n):
                self.assertEqual(tf.xxhash64(b[:n]), expected)
                if n:
                    changed = b[:n]; changed[0] ^= 1
                    self.assertNotEqual(tf.xxhash64(changed), expected)

class FormatTests(unittest.TestCase):
    def check(self, b):
        return tf.check(io.BytesIO(b))

    def test_valid(self):
        self.check(header()+record())
        self.check(header(1)+record(stage=6, kind=2, call=4, payload=bytes(2))
                   +record(call=9, payload=b'\0'+struct.pack('<I', 1)))
        self.check(header(1)+record(call=NONE, payload=b'\2'+bytes(4)))

    def test_full_calls_start_at_zero_and_are_contiguous(self):
        records=[record(stage=5,call=i,payload=b'x') for i in range(3)]
        good=header()+b''.join(records)+record(call=3,payload=struct.pack('<BI',0,3))
        self.check(good)
        # Adjust the terminal count so a missing call cannot be caught by count alone.
        missing=header()+records[0]+records[2]+record(call=3,payload=struct.pack('<BI',0,2))
        skipped_end=header()+b''.join(records)+record(call=4,payload=struct.pack('<BI',0,3))
        for bad in (missing,skipped_end,header()+record(call=1),
                    header()+record(stage=1,call=1)+record(call=2,payload=struct.pack('<BI',0,1))):
            with self.subTest(data=bad[-30:]):
                with self.assertRaisesRegex(ValueError,'call'): self.check(bad)

    def test_corrupt(self):
        good = header()+record()
        cases = [b'X'+good[1:], good[:8]+struct.pack('<I', 5)+good[12:],
                 good[:-1], header(), good+b'X', header()+record(payload=b'\0'),
                 header()+record(payload=b'\0'+struct.pack('<I', 1)),
                 header()+record(kind=1), header()+record(frame=0), header()+record(grp=0),
                 header()+record(payload=b'\3'+bytes(4)), header()+record(call=NONE),
                 header()+record(stage=1, call=NONE)+record(call=NONE,payload=b'\2'+struct.pack('<I',1)),
                 header()+record(stage=1,call=1)+record(call=1,payload=b'\0'+struct.pack('<I',1)),
                 header()+record(stage=1,call=2)+record(call=1,payload=b'\0'+struct.pack('<I',1))]
        for bad in cases:
            with self.subTest(data=bad[-30:]):
                with self.assertRaises(ValueError): self.check(bad)
        # Mutate every constrained header field independently.
        for before, after in [(b'a'*40,b'A'*40), (b'V0',b'V1'), (b'sha256:',b'SHA256:'),
                              (b'g++ test', b'g++ tes\n')]:
            with self.assertRaises(ValueError): self.check(good.replace(before, after, 1))
        for offset in (12, 13, 58):  # mode, writer, dirty
            bad=bytearray(good); bad[offset]=2
            with self.assertRaises(ValueError): self.check(bad)
        for bad in [header()[:-8]+struct.pack('<II',0,100)+record(),
                    header()[:-8]+struct.pack('<II',64,99)+record(),
                    header().replace(string('test CPU'),struct.pack('<I',1)+b'\xff')+record()]:
            with self.assertRaises(ValueError): self.check(bad)


class StageTests(unittest.TestCase):
    def wire(self, stages, mode=0):
        return header(mode)+b''.join(record(stage=a,kind=b,call=i,frame=f,grp=g,payload=p)
                                    for i,(a,b,f,g,p) in enumerate(stages))+record(call=len(stages),payload=struct.pack('<BI',0,len(stages)))

    def test_missing_and_conditional_fields(self):
        # Accepted IMU requires rounded time and both vectors; rejected IMU must omit them.
        good=struct.pack('<IBBII6d',0,0,0,12,34,*range(1,7))
        self.assertEqual(tf.check(io.BytesIO(self.wire([(1,3,NONE,NONE,good)])))[1],1)
        for payload in (good[:-8],good+bytes(8),struct.pack('<IBB',0,0,1)+bytes(8)):
            with self.subTest(payload=payload):
                with self.assertRaises(ValueError): tf.check(io.BytesIO(self.wire([(1,3,NONE,NONE,payload)])))

    def test_identifiers_and_divergence(self):
        p=struct.pack('<IBB',0,0,1)
        for stages,mode in [([(1,3,0,NONE,p)],0), ([(1,3,NONE,0,p)],0),
                            ([(1,3,NONE,NONE,p)],1), ([(6,2,0,NONE,bytes(3))],1),
                            ([(5,2,0,NONE,bytes(2))],1), ([(6,3,0,NONE,bytes(2))],1)]:
            with self.subTest(stages=stages,mode=mode):
                with self.assertRaises(ValueError): tf.check(io.BytesIO(self.wire(stages,mode)))

    def test_lidar_pairing(self):
        a=struct.pack('<II',0,0); b=struct.pack('<IBB',0,1,2)
        tf.check(io.BytesIO(self.wire([(3,2,NONE,NONE,a),(1,3,NONE,NONE,b)])))
        for stages in ([(3,2,NONE,NONE,a)],[(1,3,NONE,NONE,b)],
                       [(3,2,NONE,NONE,a),(1,3,NONE,NONE,struct.pack('<IBB',0,1,0))],
                       [(3,2,NONE,NONE,a),(1,3,NONE,NONE,struct.pack('<IBB',1,1,2))],
                       [(3,2,0,NONE,a),(1,3,NONE,NONE,b)],
                       [(3,2,NONE,0,a),(1,3,NONE,NONE,b)]):
            with self.assertRaises(ValueError): tf.check(io.BytesIO(self.wire(stages)))


    def test_frame_pairs_and_value_ranges(self):
        self.assertEqual(sources.from_sec(1.9999999996),(2,0))
        self.assertEqual(sources.from_sec(1.25),(1,250000000))
        for endian in ('<','>'):
            # Two rows, reordered xyz fields and padding at the end of each row.
            data=struct.pack(endian+'3f',3,1,2)+b'pad!'+struct.pack(endian+'3f',6,4,5)+b'pad!'
            payload=struct.pack('<III',0,1,0)+string('map')+struct.pack('<III',2,1,3)
            for name,offset in [('z',0),('x',4),('y',8)]:
                payload+=string(name)+struct.pack('<IBI',offset,7,1)
            payload+=struct.pack('<BIII',int(endian=='>'),12,16,len(data))+data+b'\1'
            if endian=='>':
                with self.assertRaises(ValueError):sources.xyz_points(2,payload)
            else:
                self.assertEqual(sources.xyz_points(2,payload),[struct.pack('<3f',1,2,3),struct.pack('<3f',4,5,6)])
        # Frame zero must carry the conditional first-frame fields.
        sync=struct.pack('<IIddBB4dI4I',2,3,1.25,2.5,0,1,9.81,0,0,-9.81,0,NONE,NONE,NONE,0)
        vin=struct.pack('<IQ',0,tf.xxhash64(b''));vout=struct.pack('<III',0,1,1)
        stages=[(2,3,0,NONE,sync),(4,1,0,NONE,vin),(4,2,0,NONE,vout)]
        tf.check(io.BytesIO(self.wire(stages)))
        for index,change in [(0,(2,3,1,NONE,sync)),(0,(2,3,0,0,sync)),
                             (1,(4,1,1,NONE,vin)),(2,(4,2,1,NONE,vout)),
                             (2,(4,2,0,NONE,vout+bytes(4))),
                             (0,(2,3,0,NONE,sync[:24]+bytes([2])+sync[25:])),
                             (0,(2,3,0,NONE,sync[:25]+bytes([0])+sync[26:]))]:
            bad=list(stages);bad[index]=change
            with self.subTest(index=index,change=change):
                with self.assertRaises(ValueError):tf.check(io.BytesIO(self.wire(bad)))
        for bad in (stages[:2],stages[:1]+stages[2:],stages+stages[:1]):
            with self.assertRaises(ValueError):tf.check(io.BytesIO(self.wire(bad)))
        for typ,result in [(2,0),(0,3)]:
            with self.assertRaises(ValueError):
                tf.check(io.BytesIO(self.wire([(1,3,NONE,NONE,struct.pack('<IBB',2,typ,result))])))


class ReviewFormatTests(unittest.TestCase):
    wire=StageTests.wire
    def frame(self, number=0, first=None, added=0, added_first=4, front=NONE, count=0):
        if first is None:first=number==0
        p=struct.pack('<IIddBB',1,2,1.25,2.5,0,first)
        if first:p+=struct.pack('<4d',9.81,0,0,-9.81)
        p+=struct.pack('<I',added)
        if added:p+=struct.pack('<I',added_first)
        p+=struct.pack('<4I',NONE,NONE,front,count)
        return (2,3,number,NONE,p)

    def pair(self, number=0, times=(1,), assignment=(0,), points=((1,2,3,4,5),)):
        pin=struct.pack('<IQ',len(assignment),0)
        pout=struct.pack('<I',len(points))+b''.join(struct.pack('<5f',*p) for p in points)
        pout+=struct.pack('<I',len(times))+struct.pack('<'+'I'*len(times),*times)
        pout+=struct.pack('<'+'I'*len(assignment),*assignment)
        return [(4,1,number,NONE,pin),(4,2,number,NONE,pout)]

    def test_imu_invalid_result_and_nsec(self):
        for p in (struct.pack('<IBB',0,0,2),struct.pack('<IBBII6d',0,0,0,1,10**9,*range(6))):
            with self.subTest(payload=p):
                with self.assertRaises(ValueError):tf.check(io.BytesIO(self.wire([(1,3,NONE,NONE,p)])))

    def test_exactly_one_voxel_pair_per_frame(self):
        for stages in ([self.frame()], [self.frame(),self.frame(1)]+self.pair(1),
                       [self.frame()]+self.pair()+self.pair()):
            with self.subTest(stages=stages):
                with self.assertRaises(ValueError):tf.check(io.BytesIO(self.wire(stages)))

    def test_voxel_counts_and_coverage(self):
        for pair in (self.pair(times=()),self.pair(times=(2,)),
                     self.pair(times=(),assignment=(),points=()),
                     self.pair(times=(0,),assignment=(),points=()),
                     self.pair(times=(2,),assignment=(),points=()),
                     self.pair(assignment=(1,)),self.pair(assignment=(NONE,))):
            with self.subTest(pair=pair):
                with self.assertRaises(ValueError):tf.check(io.BytesIO(self.wire([self.frame()]+pair)))

    def test_sync_flags_and_queue_identifiers(self):
        cases=[(self.frame(first=False),0),(self.frame(1,first=True),1),
               (self.frame(front=4,count=0),0),(self.frame(front=NONE,count=1),0),
               (self.frame(added=1,added_first=NONE),0)]
        for bad,number in cases:
            stages=([self.frame()]+self.pair()) if number else []
            with self.subTest(frame=bad):
                with self.assertRaises(ValueError):tf.check(io.BytesIO(self.wire(stages+[bad]+self.pair(number))))

    def test_time_groups_and_sorted_curvature(self):
        descending=((1,2,3,4,5),(2,3,4,5,3))
        for pair in (self.pair(times=(0,1)),
                     self.pair(times=(1,1),assignment=(0,1),points=descending),
                     self.pair(times=(2,),assignment=(0,1),points=descending)):
            with self.subTest(pair=pair):
                with self.assertRaises(ValueError):tf.check(io.BytesIO(self.wire([self.frame()]+pair)))

    def test_input_record_sequence(self):
        for recs in ((NONE,),(1,),(0,2),(0,0)):
            stages=[(1,3,NONE,NONE,struct.pack('<IBB',rec,0,1)) for rec in recs]
            with self.subTest(recs=recs):
                with self.assertRaises(ValueError):tf.check(io.BytesIO(self.wire(stages)))

    def test_sync_record_identifiers_and_initialization(self):
        valid=self.frame()
        for lidar,trigger in ((NONE,2),(1,NONE),(3,2)):
            payload=struct.pack('<II',lidar,trigger)+valid[4][8:]
            with self.subTest(lidar=lidar,trigger=trigger):
                with self.assertRaises(ValueError):
                    tf.check(io.BytesIO(self.wire([(2,3,0,NONE,payload)]+self.pair())))
        with self.assertRaises(ValueError):
            tf.check(io.BytesIO(self.wire([self.frame(added=1,added_first=0)]+self.pair())))

    def test_abnormal_terminal_allows_interrupted_stage(self):
        for stages in ([(3,2,NONE,NONE,struct.pack('<II',0,0))],
                       [self.frame()],[self.frame()]+self.pair()[:1]):
            for reason in (0,1,2):
                wire=self.wire(stages)[:-23]+record(call=len(stages),payload=struct.pack('<BI',reason,len(stages)))
                with self.subTest(stages=stages,reason=reason):
                    if reason==0:
                        with self.assertRaises(ValueError):tf.check(io.BytesIO(wire))
                    else:self.assertEqual(tf.check(io.BytesIO(wire))[2],reason)


class SourceTests(unittest.TestCase):
    def make_files(self, directory, broken=None):
        root=Path(directory)
        # Three output voxels form a 3-cycle in time order. Paired inputs make
        # reconstruction sensitive to both the assignment and f32 accumulation.
        points=[(0,0,0,2,3),(2,0,0,4,1),(4,0,0,6,2),
                (0.5,0,0,4,3),(2.5,0,0,6,1),(4.5,0,0,8,2)]
        raw=b''.join(struct.pack('<5f',*p) for p in points)
        imu_header=struct.pack('<III',0,1,250000000)+string('imu')
        imu=imu_header+struct.pack('<4d',0,0,0,1)+bytes(72)+struct.pack('<3d',1,2,3)+bytes(72)+struct.pack('<3d',4,5,6)+bytes(72)
        lidar=struct.pack('<III',0,2,0)+string('lidar')+struct.pack('<QIB3xI',0,6,0,6)
        lidar+=b''.join(struct.pack('<IfffBBB',0,*p[:3],int(p[3]),0,0) for p in points)
        plin=b'PLIOIN01'+struct.pack('<II',1,0)
        for kind,sec,nsec,p in [(1,1,250000000,imu),(3,2,0,lidar)]:
            plin+=struct.pack('<B3xIIIII',kind,sec,nsec,sec,nsec,len(p))+p
        a=struct.pack('<IBBII6d',0,0,0,1,250000000,1,2,3,4,5,6)
        if broken=='rec':a=struct.pack('<I',7)+a[4:]
        if broken=='imu_time':a=a[:10]+struct.pack('<I',250000001)+a[14:]
        if broken=='imu_angular':a=a[:14]+struct.pack('<d',1.5)+a[22:]
        s2a=struct.pack('<II',1,6)+raw+struct.pack('<6I',*range(6))
        if broken=='point':s2a=s2a[:8]+struct.pack('<f',0.125)+s2a[12:]
        if broken=='index':s2a=s2a[:-4]+struct.pack('<I',6)
        sync=struct.pack('<IIddBB4dI4I',7 if broken=='lidar_rec' else 1,1,
                         2.125 if broken=='begin' else 2,2.003,0,1,9.81,0,0,-9.81,0,NONE,NONE,NONE,0)
        out=[(2.25,0,0,5,1),(4.25,0,0,7,2),(0.25,0,0,3,3)]
        assignment=[2,0,1,2,0,1]
        if broken=='assignment':assignment=[0,1,2,0,1,2]  # Still covers every output.
        pout=struct.pack('<I',len(out))+b''.join(struct.pack('<5f',*p) for p in out)
        pout+=struct.pack('<I',len(out))+struct.pack('<'+'I'*len(out),*([1]*len(out)))+struct.pack('<6I',*assignment)
        if broken=='output_count':pout=struct.pack('<I',4)+pout[4:]
        stages=[(1,3,NONE,NONE,a),(3,2,NONE,NONE,s2a),
                (1,3,NONE,NONE,struct.pack('<IBB',1,1,0)),(2,3,0,NONE,sync),
                (4,1,0,NONE,struct.pack('<IQ',6,tf.xxhash64(raw))),(4,2,0,NONE,pout)]
        trace=StageTests().wire(stages)
        log='records imu=1 lidar=1 odometry=1 cloud_frames=1\n'
        if broken=='records':log=log.replace('imu=1','imu=2')
        if broken=='loop_back':log+='imu loop back\n'
        files=[trace,plin,log.encode(),struct.pack('<II',1,6)+raw,b'2 3000000 3\n']
        paths=[root/name for name in ('trace.bin','input.plin','run.log','dump.bin','cloud_frames.txt')]
        for path,data in zip(paths,files):path.write_bytes(data)
        return paths

    def test_independent_sources_and_single_corruptions(self):
        with tempfile.TemporaryDirectory() as directory,contextlib.redirect_stdout(io.StringIO()):
            sources.check(*self.make_files(directory))
            for broken in ('rec','imu_time','imu_angular','point','index','lidar_rec','begin',
                           'output_count','assignment','records','loop_back'):
                with self.subTest(broken=broken):
                    with self.assertRaises(ValueError):sources.check(*self.make_files(directory,broken))

    def make_two_frames(self,directory,broken=None):
        paths=self.make_files(directory)
        records=list(sources.plin(paths[1]))
        with paths[1].open('ab') as f:
            for (kind,sec,nsec,message),new_sec in zip(records,(3,4)):
                message=message[:4]+struct.pack('<II',new_sec,nsec)+message[12:]
                f.write(struct.pack('<B3xIIIII',kind,new_sec,nsec,new_sec,nsec,len(message))+message)
        f=io.BytesIO(paths[0].read_bytes());tf.read_header(f);stages=[]
        while True:
            stage,kind,call,frame,grp,n=struct.unpack('<BBIIII',tf.exact(f,18));p=tf.exact(f,n)
            if stage==255:break
            stages.append((stage,kind,frame,grp,p))
        second=[]
        for stage,kind,frame,grp,p in stages:
            if stage==1:
                rec=struct.unpack_from('<I',p)[0]+2;p=struct.pack('<I',rec)+p[4:]
                if rec==2:p=p[:6]+struct.pack('<I',3)+p[10:]
            elif stage==3:p=struct.pack('<I',3)+p[4:]
            elif stage==2:
                # Frame 1 has no first-frame gravity block and no appended IMU.
                p=struct.pack('<IIddBBI4I',3,4 if broken=='trigger' else 3,4,
                              4.5 if broken=='end_and_cloud' else 4.003,0,0,0,NONE,NONE,NONE,0)
            elif stage==4 and kind==1:
                n,h=struct.unpack('<IQ',p)
                if broken=='input_hash':h^=1
                if broken=='input_count':n=5
                p=struct.pack('<IQ',n,h)
            elif stage==4 and kind==2 and broken=='input_count':p=p[:-4]
            second.append((stage,kind,1 if frame!=NONE else NONE,grp,p))
        paths[0].write_bytes(StageTests().wire(stages+second))
        dump=paths[3].read_bytes();paths[3].write_bytes(dump+struct.pack('<I',3)+dump[4:])
        paths[2].write_text('records imu=2 lidar=2 odometry=2 cloud_frames=2\n')
        paths[4].write_bytes(paths[4].read_bytes()+(b'4 500000000 3\n' if broken=='end_and_cloud' else b'4 3000000 3\n'))
        return paths

    def test_two_frames_inlet_trigger_and_independent_end(self):
        with tempfile.TemporaryDirectory() as directory,contextlib.redirect_stdout(io.StringIO()):
            sources.check(*self.make_two_frames(directory))
            for broken in ('input_hash','input_count','trigger','end_and_cloud'):
                with self.subTest(broken=broken):
                    with self.assertRaises(ValueError):sources.check(*self.make_two_frames(directory,broken))


class InputCutTests(unittest.TestCase):
    def source(self, directory):
        path=Path(directory)/'input.plin'
        lidar=struct.pack('<B3xIIIII',3,1,0,1,0,3)+b'xyz'
        path.write_bytes(b'PLIOIN01'+struct.pack('<II',1,0)+lidar)
        return path

    def test_cut_stops_before_following_imu(self):
        with tempfile.TemporaryDirectory() as d:
            source=self.source(d); first=source.read_bytes()
            source.write_bytes(first+struct.pack('<B3xIIIII',1,1,0,1,0,1)+b'i'+first[16:])
            dest=Path(d)/'cut.plin'; inputs.cut(source,dest,1)
            self.assertEqual(dest.read_bytes(),first)

    def test_mutations(self):
        with tempfile.TemporaryDirectory() as d:
            source=Path(d)/'input.plin'
            records=[]
            for kind,sec in [(1,10),(3,11),(1,12),(3,13)]:
                payload=struct.pack('<III',99,sec,100)+string('map')
                if kind==3:
                    payload+=struct.pack('<QIB3xI',0,2,0,2)+struct.pack('<IfffBBB',0,1,2,3,4,0,0)*2
                else: payload+=bytes(296)
                records.append(struct.pack('<B3xIIIII',kind,sec,100,sec,100,len(payload))+payload)
            source.write_bytes(b'PLIOIN01'+struct.pack('<II',1,0)+b''.join(records))
            reverse=Path(d)/'reverse.plin';inputs.reverse(source,reverse,2)
            data=reverse.read_bytes(); offset=16+len(records[0])+len(records[1])
            self.assertEqual(struct.unpack_from('<II',data,offset+12),(9,999000100))
            self.assertEqual(struct.unpack_from('<II',data,offset+28),(9,999000100))
            blind=Path(d)/'blind.plin';inputs.blind(source,blind,3)
            before=source.read_bytes();after=blind.read_bytes();start=16+sum(map(len,records[:3]))+24+19+20
            expected=bytearray(before)
            for i in range(2):expected[start+19*i+4:start+19*i+16]=bytes(12)
            self.assertEqual(after,expected)
            for operation in (inputs.reverse,inputs.blind):
                with self.assertRaises(FileExistsError): operation(source,blind,3)
            with self.assertRaises(ValueError):inputs.reverse(source,Path(d)/'bad.plin',0)
            with self.assertRaises(ValueError):inputs.blind(source,Path(d)/'bad.plin',2)

    def test_short_input_leaves_no_partial_output(self):
        with tempfile.TemporaryDirectory() as d:
            source=self.source(d); dest=Path(d)/'cut.plin'
            with self.assertRaisesRegex(ValueError,'LiDAR.*2'):
                inputs.cut(source,dest,2)
            self.assertFalse(dest.exists())
            self.assertEqual(sorted(p.name for p in Path(d).iterdir()),['input.plin'])

    def test_existing_output_is_not_overwritten(self):
        with tempfile.TemporaryDirectory() as d:
            source=self.source(d); dest=Path(d)/'cut.plin'; dest.write_bytes(b'keep')
            with self.assertRaises(FileExistsError): inputs.cut(source,dest,1)
            self.assertEqual(dest.read_bytes(),b'keep')
            self.assertEqual(sorted(p.name for p in Path(d).iterdir()),['cut.plin','input.plin'])

    def test_success_is_exact_prefix(self):
        with tempfile.TemporaryDirectory() as d:
            source=self.source(d); dest=Path(d)/'cut.plin'
            inputs.cut(source,dest,1)
            self.assertEqual(dest.read_bytes(),source.read_bytes())



class WrapperTests(unittest.TestCase):
    """Host-wrapper preparation only; Docker execution itself is covered by the shell integration tests."""
    def setUp(self):
        self.temporary=tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root=Path(self.temporary.name)
        self.calls=self.root/'docker.calls'
        bindir=self.root/'bin'; bindir.mkdir()
        docker=bindir/'docker'
        docker.write_text(r"""#!/usr/bin/env python3
import os,sys
from pathlib import Path
with open(os.environ['STUB_DOCKER_CALLS'],'a') as f: f.write(sys.argv[1]+'\n')
if sys.argv[1:3]==['image','inspect']:
    print('sha256:'+'b'*64)
else:
    for arg in sys.argv[1:]:
        if arg.endswith(':/out'):
            (Path(arg[:-5])/'run.log').write_text('stub run\n')
""")
        docker.chmod(0o755)
        lscpu=bindir/'lscpu'
        lscpu.write_text("#!/bin/sh\nprintf 'Model name: First CPU\\nModel name: Second CPU\\n'\n")
        lscpu.chmod(0o755)
        source=self.root/'input.plin'; source.write_bytes(b'wrapper preparation only')
        self.env=dict(os.environ)
        for key in ('EXTRA_CXX_FLAGS','TRACE_FILE','POINTLIO_TRACE_TEST_FILE'):
            self.env.pop(key,None)
        self.env.update(PATH=str(bindir)+os.pathsep+self.env['PATH'],
                        INPUT_FILE=str(source),OMP_NUM_THREADS='1',STUB_DOCKER_CALLS=str(self.calls))
        self.runner=Path(__file__).resolve().with_name('run_trace.sh')

    def run_wrapper(self,out,**variables):
        env=dict(self.env); env.update(variables)
        return subprocess.run([str(self.runner),'full','avia-quick-shack',str(out)],
                              env=env,capture_output=True,text=True)

    def test_nonempty_output_is_untouched(self):
        out=self.root/'existing'; out.mkdir()
        (out/'meta.txt').write_bytes(b'keep metadata')
        (out/'.hidden').mkdir(); (out/'.hidden'/'sentinel').write_bytes(b'keep hidden file')
        before={str(p.relative_to(out)):p.read_bytes() for p in out.rglob('*') if p.is_file()}
        result=self.run_wrapper(out)
        self.assertNotEqual(result.returncode,0,result.stdout+result.stderr)
        self.assertEqual({str(p.relative_to(out)):p.read_bytes() for p in out.rglob('*') if p.is_file()},before)
        self.assertFalse(self.calls.exists(),'nonempty output must be refused before invoking Docker')

    def test_cpu_uses_first_model_name(self):
        out=self.root/'cpu'; out.mkdir()  # An existing empty output remains valid.
        result=self.run_wrapper(out)
        self.assertEqual(result.returncode,0,result.stdout+result.stderr)
        metadata=(out/'meta.txt').read_text()
        self.assertIn('cpu=First CPU',metadata.splitlines())
        self.assertNotIn('Second CPU',metadata)

    def test_legacy_trace_file_is_ignored(self):
        out=self.root/'legacy'
        result=self.run_wrapper(out,TRACE_FILE='/accidental')
        self.assertEqual(result.returncode,0,result.stdout+result.stderr)
        lines=(out/'meta.txt').read_text().splitlines()
        self.assertIn('trace_file=/out/trace.bin',lines)
        self.assertFalse(any(line.startswith('trace_test_file=') for line in lines))

    def test_explicit_test_file_is_recorded(self):
        out=self.root/'override'
        result=self.run_wrapper(out,POINTLIO_TRACE_TEST_FILE='/dev/full')
        self.assertEqual(result.returncode,0,result.stdout+result.stderr)
        lines=(out/'meta.txt').read_text().splitlines()
        self.assertIn('trace_file=/dev/full',lines)
        self.assertIn('trace_test_file=/dev/full',lines)


def fixture_tests(path):
    """Define fixture-dependent cases only when the caller explicitly requests them."""
    directory=Path(path)
    class FixtureTests(unittest.TestCase):
        def setUp(self):
            self.assertTrue(directory.is_dir(),f'fixture directory does not exist: {directory}')

        def check(self,data):
            return tf.check(io.BytesIO(data))

        def test_successful_cli_runs(self):
            d=directory
            for name,mode,interval in [('full-thin',0,64),('full-no-thin',0,1),
                                       ('full-repeat',0,1),('divergence-thin',1,64),('divergence-no-thin',1,1)]:
                with self.subTest(name=name):
                    h,count,reason=self.check((d/name/'trace.bin').read_bytes())
                    self.assertEqual((h['mode'],h['interval'],h['first'],reason),(mode,interval,100,0))
                    self.assertGreater(count,0) if mode==0 else self.assertEqual(count,0)
                    # Implementation instructions §3.4: the provisional PLIN must
                    # produce at least 10 odometry outputs, rather than a copied run result.
                    match=re.search(r'\bodometry=(\d+)\b',(d/name/'run.log').read_text())
                    self.assertIsNotNone(match)
                    self.assertGreaterEqual(int(match.group(1)),10)
            self.assertEqual((d/'full-no-thin/trace.bin').read_bytes(),(d/'full-repeat/trace.bin').read_bytes())

        def test_stage_fixture(self):
            data=(directory/'stages.bin').read_bytes()
            tf.check(io.BytesIO(data)); stream=io.BytesIO(data);tf.read_header(stream)
            values=[]
            while True:
                stage,kind,call,frame,grp,n=struct.unpack('<BBIIII',stream.read(18))
                payload=stream.read(n)
                if stage==255:break
                values.append((stage,kind,frame,payload))
            pl=struct.pack('<5f',1,2,3,4,5)
            first=(struct.pack('<IIddBBd3dII4I',2,3,1.25,2.5,1,1,9.75,7,8,9,2,3,4,5,6,7))
            second=struct.pack('<IIddBBI4I',2,3,1.25,2.5,1,0,0,4,5,6,7)
            expected=[(1,3,NONE,struct.pack('<IBBII6d',0,0,0,12,34,1,2,3,4,5,6)),
                      (1,3,NONE,struct.pack('<IBB',1,0,1)),
                      (3,2,NONE,struct.pack('<II',2,1)+pl+struct.pack('<I',17)),
                      (1,3,NONE,struct.pack('<IBB',2,1,0)),
                      (3,2,NONE,struct.pack('<II',3,0)),(1,3,NONE,struct.pack('<IBB',3,1,2)),
                      (2,3,0,first),(4,1,0,struct.pack('<IQ',1,tf.xxhash64(pl))),
                      (4,2,0,struct.pack('<I',1)+pl+struct.pack('<III',1,1,0)),
                      (2,3,1,second),(4,1,1,struct.pack('<IQ',0,tf.xxhash64(b''))),
                      (4,2,1,struct.pack('<III',0,1,1))]
            self.assertEqual(values,expected)
            # Every individual field omission must invalidate the corresponding payload.
            for stage,kind,frame,payload in values:
                with self.subTest(stage=stage,kind=kind,frame=frame):
                    with self.assertRaises(ValueError):
                        tf.decode_payload(stage,kind,payload[:-1],1 if frame==0 else 0)
                    with self.assertRaises(ValueError):
                        tf.decode_payload(stage,kind,payload[:-4],1 if frame==0 else 0)

        def test_wrapper_retry(self):
            d=directory/'runner-devfull'
            self.assertIn('trace_test_file=/dev/full',(d/'meta.txt').read_text().splitlines())
            retries=[line for line in (d/'meta.txt').read_text().splitlines() if line.startswith('trace_retry=')]
            self.assertEqual(retries,['trace_retry=1 reason=trace_write_failure exit_code=3'])
            first=(d/'run-attempt1.log').read_bytes()
            self.assertIn(b'trace flush failed',first)
            self.assertEqual(first,(d/'run.log').read_bytes())
            self.assertFalse((d/'trace.bin').exists())

        def test_cpp_fixture(self):
            d=directory
            valid=(d/'valid.bin').read_bytes()
            self.assertEqual(valid[:len(header())],header())
            self.check(valid)
            self.check((d/'valid-divergence.bin').read_bytes())
            raw=(d/'canonical.bin').read_bytes()
            def verify(data):
                r=tf.Canonical(io.BytesIO(data))
                rot=[0,0,1,1,0,0,0,1,0]; offset=[0,-1,0,0,0,1,-1,0,0]
                self.assertEqual(r.STATE(),[1,2,3]+rot+offset+list(range(4,25)))
                self.assertEqual(r.COV(),[[100*i+j+0.25 for j in range(30)] for i in range(30)])
                self.assertEqual(r.HX(),[[100*i+j+0.5 for j in range(12)] for i in range(2)])
                self.assertEqual(r.Z(),[-2.25,3.5]); self.assertEqual(r.PL(),[1,2,3,4,5])
                self.assertEqual(r.PW(),[1,2,3,4]); self.assertEqual(r.NEAR(),[9,2,7])
                self.assertEqual(r.CELL(),([-1,2,-3],4)); self.assertEqual(r.H(),0x0123456789abcdef)
                self.assertEqual(r.PQ(),[1,2,3]); self.assertTrue(r.B()); self.assertEqual(r.V3(),[6,7,8])
                self.assertEqual(r.stream.read(), b'')
            verify(raw)
            # Transpose the covariance bytes to model an accidental Eigen memory dump.
            bad=bytearray(raw); vals=struct.unpack_from('<900d',raw,336)
            struct.pack_into('<900d',bad,336,*(vals[j*30+i] for i in range(30) for j in range(30)))
            with self.assertRaises(AssertionError): verify(bad)
            # Each SO3 independently transposed, preserving the surrounding fields.
            for start in (3*8,12*8):
                bad=bytearray(raw); vals=struct.unpack_from('<9d',raw,start)
                struct.pack_into('<9d',bad,start,*(vals[j*3+i] for i in range(3) for j in range(3)))
                with self.assertRaises(AssertionError): verify(bad)
            # Column-major HX, with the same row count and byte length.
            start=336+900*8+4
            bad=bytearray(raw); vals=struct.unpack_from('<24d',raw,start)
            struct.pack_into('<24d',bad,start,*(vals[i*12+j] for j in range(12) for i in range(2)))
            with self.assertRaises(AssertionError): verify(bad)
        def test_all_cpp_trace_files(self):
            expected={'valid':0,'valid-divergence':0,'reason1':1,'rec':2,'close':0,'finish-none':2,
                      'canonical':None,'partial':None,'stages':0}
            expected.update({f'overflow{i}':2 for i in range(3)})
            expected.update({f'pid{i}':reason for i,reason in enumerate((0,2,2,2,2,2))})
            expected.update({f'pid-large{i}':2 for i in range(3)})
            self.assertEqual({p.stem for p in directory.glob('*.bin')},set(expected))
            for name,reason in expected.items():
                with self.subTest(file=name):
                    data=(directory/(name+'.bin')).read_bytes()
                    if reason is None:
                        with self.assertRaises(ValueError): self.check(data)
                    else:
                        _,_,actual=self.check(data)
                        self.assertEqual(actual,reason)
    return FixtureTests

def suite(fixtures=None):
    classes=[HashTests,FormatTests,InputCutTests,WrapperTests,StageTests,ReviewFormatTests,SourceTests]
    if fixtures is not None:
        classes.append(fixture_tests(fixtures))
    return unittest.TestSuite(unittest.defaultTestLoader.loadTestsFromTestCase(c) for c in classes)

if __name__ == '__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--fixtures',type=Path)
    parser.add_argument('--expect-tests',type=int)
    args=parser.parse_args()
    tests=suite(args.fixtures)
    if args.expect_tests is not None and tests.countTestCases()!=args.expect_tests:
        parser.error(f'expected {args.expect_tests} tests, assembled {tests.countTestCases()}')
    result=unittest.TextTestRunner().run(tests)
    sys.exit(0 if result.wasSuccessful() and not result.skipped and
             (args.expect_tests is None or result.testsRun==args.expect_tests) else 1)
