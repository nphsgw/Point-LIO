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
from s7_cases import S7Tests, pair as s7_pair
from s8_s9_cases import S8S9Tests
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

def lidar_receptions(n):
    return [s for rec in range(n) for s in
            [(3,2,NONE,NONE,struct.pack('<II5fI',rec,1,1,2,3,4,5,0)),
             (1,3,NONE,NONE,struct.pack('<IBB',rec,1,0))]]

def state_fixture():
    return [1,2,3]+[0,0,1,1,0,0,0,1,0]+[0,-1,0,0,0,1,-1,0,0]+list(range(4,25))

def initialization_payloads():
    state=struct.pack('<42d',*state_fixture())
    cov=struct.pack('<900d',*(100*r+c+0.25 for r in range(30) for c in range(30)))
    point=struct.pack('<5f',1,2,3,4,5)
    cell=struct.pack('<iiiI',-1,2,-3,4)
    return [struct.pack('<Bi6dII',1,1,*([0]*6),1,9),
            struct.pack('<6dBiB',1,2,3,4,5,6,0,102,0),
            struct.pack('<4d',1,2,3,9.75)+state+struct.pack('<Q',tf.xxhash64(cov)),
            b'\2'+state+cov+b'\0\0',state+struct.pack('<I',1)+point+struct.pack('<I',17),
            struct.pack('<4fB',1,2,3,4,0),
            struct.pack('<4fBIII',1,2,3,4,1,0,18,1)+cell+struct.pack('<Q',42)]

def read_stages(path):
    stages=[]
    with Path(path).open('rb') as f:
        tf.read_header(f)
        while True:
            s,k,call,frame,g,n=struct.unpack('<BBIIII',tf.exact(f,18));p=tf.exact(f,n)
            if s==255:return stages
            stages.append((s,k,frame,g,p))


def group_payloads(update_last=1.0,imu_time=3.0):
    state=struct.pack('<42d',*state_fixture())
    cov=struct.pack('<900d',*(100*r+c+0.25 for r in range(30) for c in range(30)))
    hashes=struct.pack('<QQ',tf.xxhash64(state),tf.xxhash64(cov))
    queue=struct.pack('<4I',2,3,4,5)
    tail=state+hashes
    return [(8,1,struct.pack('<Bii3d',1,-1,0,4,2,update_last)+queue),
            (8,2,queue+struct.pack('<2d',2,update_last)),
            (9,1,hashes+struct.pack('<dId',2,3,imu_time)),
            (9,2,struct.pack('<2d',imu_time-2,imu_time)+tail+bytes(2)),
            (10,1,hashes+cov+struct.pack('<Idd',3,imu_time,update_last)),
            (10,2,struct.pack('<2d',imu_time-update_last,imu_time)+tail+cov+bytes(2)),
            (11,1,hashes+struct.pack('<6d',1,2,3,4,5,6)),
            (11,2,bytes([0,1,0,1,0,1])+struct.pack('<6d',7,8,9,10,11,12)+tail+cov+bytes(2)),
            (12,1,hashes+struct.pack('<2d',imu_time,4)+queue),
            (12,2,struct.pack('<2d',4-imu_time,4)+tail+bytes(2)),
            (13,1,s7_pair()[0]),(13,2,s7_pair()[1])]

def synthetic_groups(frame,times,first,s7_start=0):
    result=[];idx=-1
    for group,count in enumerate(times):
        for stage,kind,payload in group_payloads():
            if (stage,kind)==(8,1):
                payload=bytearray(payload);struct.pack_into('<Bii',payload,0,int(first),idx,group);payload=bytes(payload)
            if stage==13:payload=s7_pair(s7_start+group,idx,group,(0,)*count,True,group==0)[kind-1]
            result.append((stage,kind,frame,group,payload))
        idx+=count;first=False
    return result+frame_tail(frame,sum(times))

def frame_tail(frame,n=1):
    from s8_s9_cases import S9
    if n>4:
        return [(14,3,frame,NONE,S9),(15,1,frame,NONE,struct.pack('<BIQQ',1,n,0,0)),
                (15,2,frame,NONE,struct.pack('<IIIQ',0,0,0,0))]
    return [(14,3,frame,NONE,S9),(15,1,frame,NONE,b'\0')]

class GroupTests(unittest.TestCase):
    def stages(self,update_last=1.0,imu_time=3.0):
        base=InitializationTests().stages()
        rec=lidar_receptions(4)[-2:]
        sync=struct.pack('<IIddBBI4I',3,3,4,4.01,0,0,0,NONE,NONE,NONE,0)
        return base+rec+[(2,3,3,NONE,sync)]+ReviewFormatTests().pair(3)+[(s,k,3,0,p) for s,k,p in group_payloads(update_last,imu_time)]+frame_tail(3)

    def payload_cases(self):
        # Independent wire values from specification 4.1/4.3; no C++ output.
        cases=[(8,1,struct.pack('<Bii3d4I',1,-7,31,41.25,42.5,43.75,51,52,53,54),
                dict(first=True,idx=-7,k=31,current=41.25,predict_last=42.5,update_last=43.75,last=51,next=52,front=53,count=54)),
               (8,2,struct.pack('<4I2d',61,62,63,64,71.25,72.5),
                dict(last=61,next=62,front=63,count=64,predict_last=71.25,update_last=72.5))]
        for stage in (9,10,11,12):
            base=100*stage
            state=[base+i+0.125 for i in range(42)]
            cov=[[base+1000+30*r+c+0.25 for c in range(30)] for r in range(30)]
            state_wire=struct.pack('<42d',*state)
            cov_wire=struct.pack('<900d',*(x for row in cov for x in row))
            # xxHash64 has its own reference-vector tests. These hashes cover
            # independently specified row-major bytes, including asymmetric COV.
            sh=tf.xxhash64(state_wire);ch=tf.xxhash64(cov_wire)
            inlet=dict(state_hash=0x0123456789abcdef+stage,cov_hash=0xfedcba9876543210-stage)
            pin=struct.pack('<QQ',inlet['state_hash'],inlet['cov_hash'])
            if stage==9:
                pin+=struct.pack('<dId',81.25,82,83.5)
                inlet.update(predict_last=81.25,imu_rec=82,imu_time=83.5)
            elif stage==10:
                inlet['cov_hash']=ch;pin=struct.pack('<QQ',inlet['state_hash'],ch)
                pin+=cov_wire+struct.pack('<Idd',91,92.25,93.5)
                inlet.update(cov=cov,imu_rec=91,imu_time=92.25,update_last=93.5)
            elif stage==11:
                pin+=struct.pack('<6d',101.25,102.5,103.75,104.125,105.375,106.625)
                inlet.update(angular=[101.25,102.5,103.75],acceleration=[104.125,105.375,106.625])
            else:
                pin+=struct.pack('<2d4I',111.25,112.5,113,114,115,116)
                inlet.update(predict_last=111.25,current=112.5,last=113,next=114,front=115,count=116)
            outlet=dict(state=state,state_hash=sh,cov_hash=ch,state_bad=False,cov_bad=False)
            if stage==11:
                pout=bytes([1,0,1,0,0,1])+struct.pack('<6d',121.25,122.5,123.75,124.125,125.375,126.625)
                outlet.update(saturation=[True,False,True,False,False,True],z=[121.25,122.5,123.75,124.125,125.375,126.625])
            else:
                pout=struct.pack('<2d',base+51.25,base+52.5)
                outlet.update(dt=base+51.25)
                outlet['update_last' if stage==10 else 'predict_last']=base+52.5
            pout+=state_wire+struct.pack('<QQ',sh,ch)
            if stage in (10,11):pout+=cov_wire;outlet['cov']=cov
            pout+=bytes(2)
            cases.extend([(stage,1,pin,inlet),(stage,2,pout,outlet)])
        return cases

    def test_payload_fields_and_each_omission(self):
        cases=self.payload_cases();self.assertEqual(len(cases),10)
        for stage,kind,payload,expected in cases:
            with self.subTest(stage=stage,kind=kind):
                self.assertEqual(tf.decode_payload(stage,kind,payload),expected)
                for i in range(len(payload)):
                    with self.assertRaises(ValueError,msg=f'{stage}/{kind} omission at {i}'):
                        tf.decode_payload(stage,kind,payload[:i]+payload[i+1:])
                with self.assertRaises(ValueError):tf.decode_payload(stage,kind,payload+b'\0')

    def test_out_hash_bit_flips(self):
        checked=0
        for stage,kind,payload,_ in self.payload_cases():
            if kind!=2 or stage==8:continue
            state_start=54 if stage==11 else 16
            for field,offset in [('state',state_start+336)]+([('cov',state_start+344)] if stage in (10,11) else []):
                bad=bytearray(payload);bad[offset]^=1;checked+=1
                with self.subTest(stage=stage,field=field):
                    with self.assertRaisesRegex(ValueError,field+' hash'):tf.decode_payload(stage,kind,bad)
        self.assertEqual(checked,6)

    def two_groups(self):
        stages=self.stages()[:-2];start=len(stages)-12
        pair=ReviewFormatTests().pair(3,times=(2,1),assignment=(0,1,2),points=((1,2,3,4,5),(6,7,8,9,5),(11,12,13,14,10)))
        stages[start-2:start]=pair
        for j in (start+10,start+11):
            stages[j]=(*stages[j][:4],s7_pair(0,-1,0,(0,0))[stages[j][1]-1])
        second=[]
        for stage,kind,frame,_,payload in stages[start:]:
            if (stage,kind)==(8,1):
                payload=bytearray(payload);struct.pack_into('<Bii',payload,0,0,1,1);payload=bytes(payload)
            if stage==13:payload=s7_pair(1,1,1,(0,),True,False)[kind-1]
            second.append((stage,kind,frame,1,payload))
        return stages+second+frame_tail(3)

    def test_group_count_at_frame_end(self):
        stages=self.two_groups();InitializationTests().check_stages(stages)
        for label,bad in [('last group',stages[:-14]),('all groups',stages[:-26])]:
            for boundary in ('terminal','reception'):
                with self.subTest(missing=label,boundary=boundary):
                    if boundary=='reception':bad_wire=bad+[(1,3,NONE,NONE,struct.pack('<IBB',4,0,1))]
                    else:bad_wire=bad
                    with self.assertRaisesRegex(ValueError,'group count'):InitializationTests().check_stages(bad_wire)
        # Initialization-only frames must remain valid with zero groups.
        InitializationTests().check_stages(InitializationTests().stages())

    def test_s0_idx_and_first(self):
        stages=self.two_groups();InitializationTests().check_stages(stages)
        starts=[i for i,x in enumerate(stages) if x[:2]==(8,1)]
        self.assertEqual(len(starts),2)
        for group,i in enumerate(starts):
            for field,offset,fmt,value in [('idx',1,'i',-2 if group==0 else 0),('first',0,'B',group)]:
                bad=list(stages);payload=bytearray(bad[i][4]);struct.pack_into('<'+fmt,payload,offset,value)
                bad[i]=(*bad[i][:4],bytes(payload))
                with self.subTest(group=group,field=field):
                    with self.assertRaisesRegex(ValueError,'S0 '+field):InitializationTests().check_stages(bad)

        next_frame=lidar_receptions(5)[-2:]+[(2,3,4,NONE,struct.pack('<IIddBBI4I',4,4,5,5.01,0,0,0,NONE,NONE,NONE,0))]
        next_frame+=ReviewFormatTests().pair(4)+synthetic_groups(4,[1],False,2)
        InitializationTests().check_stages(stages+next_frame)
        i=next(i for i,x in enumerate(next_frame) if x[:2]==(8,1))
        next_frame[i]=(*next_frame[i][:4],b'\1'+next_frame[i][4][1:])
        with self.assertRaisesRegex(ValueError,'S0 first'):InitializationTests().check_stages(stages+next_frame)

    def test_group_order_and_identifiers(self):
        stages=self.stages();InitializationTests().check_stages(stages)
        start=len(stages)-14
        for i in range(10):
            with self.subTest(missing=i):
                # Removing a whole optional S5/S6 pair is checked separately below.
                with self.assertRaises(ValueError):InitializationTests().check_stages(stages[:start+i]+stages[start+i+1:])
        for i in range(start,len(stages)-2):
            for f,g in [(NONE,0),(2,0),(3,NONE),(3,1)]:
                bad=stages.copy();s,k,_,_,p=bad[i];bad[i]=(s,k,f,g,p)
                with self.subTest(position=i,frame=f,grp=g):
                    with self.assertRaises(ValueError):InitializationTests().check_stages(bad)
        for a,b in [(2,4),(4,6),(6,8)]:
            bad=stages.copy();bad[start+a:start+a+2],bad[start+b:start+b+2]=bad[start+b:start+b+2],bad[start+a:start+a+2]
            with self.assertRaises(ValueError):InitializationTests().check_stages(bad)
        # An independent zero-dt_cov input is the valid no-S5/S6 case.
        zero=self.stages(update_last=3.0)
        short=zero[:start+4]+zero[start+8:]
        InitializationTests().check_stages(short)
        for cut in [(4,6),(6,8)]:
            with self.assertRaises(ValueError):InitializationTests().check_stages(stages[:start+cut[0]]+stages[start+cut[1]:])
        bad=stages.copy();i=start+5;p=bytearray(bad[i][4]);struct.pack_into('<d',p,0,0);bad[i]=(*bad[i][:4],bytes(p))
        with self.assertRaises(ValueError):InitializationTests().check_stages(bad)

    def test_s5_presence_from_covariance_time(self):
        positive=self.stages();start=len(positive)-14
        missing=positive[:start+4]+positive[start+8:]
        with self.subTest(case='positive dt missing S5/S6'):
            with self.assertRaisesRegex(ValueError,'S5 presence'):InitializationTests().check_stages(missing)
        # Even an as-yet unread stage may not intervene between S5 and S6.
        interrupted=positive[:start+6]+[(15,1,3,NONE,b'')]+positive[start+6:]
        with self.assertRaisesRegex(ValueError,'S6 must immediately'):InitializationTests().check_stages(interrupted)
        # Cover both zero and negative subtraction, matching the C++ > 0.0 test.
        for last in (3.0,4.0):
            zero=self.stages(update_last=last)
            short=zero[:start+4]+zero[start+8:]
            InitializationTests().check_stages(short)
            # Keep the S5 pair internally consistent so only its presence is bad.
            unexpected=zero[:start+4]+positive[start+4:start+8]+zero[start+8:]
            with self.subTest(update_last=last):
                with self.assertRaisesRegex(ValueError,'S5 presence'):InitializationTests().check_stages(unexpected)
        # A positive adjacent f64 must be treated as positive, with no tolerance.
        tiny=struct.unpack('<d',struct.pack('<Q',struct.unpack('<Q',struct.pack('<d',3.0))[0]+1))[0]
        InitializationTests().check_stages(self.stages(update_last=3.0,imu_time=tiny))

    def test_covariance_time_after_s5_out(self):
        stages=self.stages();start=len(stages)-14
        # The first S5 moves time_update_last from 1 to 3. A second S4i at 3
        # must therefore omit S5/S6, even within the same group.
        repeated=stages[:start+8]+stages[start+2:start+4]+stages[start+8:]
        InitializationTests().check_stages(repeated)
        unexpected=stages[:start+8]+stages[start+2:start+8]+stages[start+8:]
        with self.assertRaisesRegex(ValueError,'S5 presence'):InitializationTests().check_stages(unexpected)
        # S0 OUT supplies the current group's update time afresh.
        InitializationTests().check_stages(self.two_groups())

    def test_prediction_pair_time_relations(self):
        stages=self.stages();InitializationTests().check_stages(stages)
        checked=0
        for stage,name in ((9,'predict_last'),(10,'update_last'),(12,'predict_last')):
            i=next(i for i,x in enumerate(stages) if x[:2]==(stage,2))
            for field,offset in (('dt',0),(name,8)):
                bad=list(stages);payload=bytearray(bad[i][4])
                # One bit changes one ulp for these positive, finite f64 values.
                payload[offset]^=1;bad[i]=(*bad[i][:4],bytes(payload));checked+=1
                with self.subTest(stage=stage,field=field):
                    with self.assertRaisesRegex(ValueError,f'S{stage} pair {field}'):
                        InitializationTests().check_stages(bad)
        self.assertEqual(checked,6)
        # Complete equality also distinguishes -0.0 from the computed +0.0.
        zero=self.stages(update_last=3.0,imu_time=2.0);start=len(zero)-14
        zero=zero[:start+4]+zero[start+8:];InitializationTests().check_stages(zero)
        i=next(i for i,x in enumerate(zero) if x[:2]==(9,2))
        payload=bytearray(zero[i][4]);struct.pack_into('<d',payload,0,-0.0);zero[i]=(*zero[i][:4],bytes(payload))
        with self.assertRaisesRegex(ValueError,'S9 pair dt'):InitializationTests().check_stages(zero)

    def test_divergence_requires_initial_state(self):
        for stage in (9,10,11,12):
            with self.subTest(stage=stage):
                with self.assertRaisesRegex(ValueError,'missing S3b'):
                    tf.check(io.BytesIO(StageTests().wire([(stage,2,0,0,bytes(2))],1)))

    def test_nonfinite_fields(self):
        for s,k,p in group_payloads():
            if k!=2 or s in (8,13):continue
            state_offset=54 if s==11 else 16
            for index in range(42):
                bad=bytearray(p);struct.pack_into('<d',bad,state_offset+8*index,float('nan'))
                struct.pack_into('<Q',bad,state_offset+336,tf.xxhash64(bad[state_offset:state_offset+336]))
                with self.assertRaisesRegex(ValueError,'nonfinite'):tf.decode_payload(s,k,bad)
                bad[-2]=1;self.assertTrue(tf.decode_payload(s,k,bad)['state_bad'])
            if s in (10,11):
                bad=bytearray(p);struct.pack_into('<d',bad,len(p)-10,float('inf'))
                cov_start=state_offset+352
                struct.pack_into('<Q',bad,state_offset+344,tf.xxhash64(bad[cov_start:cov_start+7200]))
                with self.assertRaisesRegex(ValueError,'nonfinite'):tf.decode_payload(s,k,bad)
                bad[-1]=1;self.assertTrue(tf.decode_payload(s,k,bad)['cov_bad'])

class InitializationTests(unittest.TestCase):
    def check_stages(self,stages,reason=0):
        wire=StageTests().wire(stages)
        wire=wire[:-23]+record(call=len(stages),payload=struct.pack('<BI',reason,len(stages)))
        return tf.check(io.BytesIO(wire))

    def stages(self):
        # 3フレーム: IMUなし、初期化完了+地図未作成、地図作成。
        stages=lidar_receptions(3);state=struct.pack('<42d',*([0]*42));cov=bytes(7200)
        for frame in range(3):
            sync=struct.pack('<IIddBB',frame,2,frame+1,frame+1.01,frame<2,frame==0)
            if frame==0:sync+=struct.pack('<4d',9.81,0,0,-9.81)
            added=int(frame==1);sync+=struct.pack('<I',added)
            if added:sync+=struct.pack('<I',0)
            sync+=struct.pack('<4I',NONE,NONE,NONE,0)
            stages.append((2,3,frame,NONE,sync))
            if frame==1:
                stages.extend([(5,1,frame,NONE,struct.pack('<Bi6dII',1,1,*([0]*6),1,0)),
                               (5,2,frame,NONE,struct.pack('<6dBiB',*range(6),0,2,0))])
            stages+=ReviewFormatTests().pair(frame)
            if frame==1:
                stages.extend([(6,1,frame,NONE,struct.pack('<4d',3,4,5,9.81)+state+struct.pack('<Q',tf.xxhash64(cov))),
                               (6,2,frame,NONE,b'\2'+state+cov+b'\0\0')])
            if frame>=1:
                pin=state+struct.pack('<I5fI',1,1,2,3,4,5,frame-1)
                pout=struct.pack('<4fB',1,2,3,4,frame==2)
                if frame==2:pout+=struct.pack('<IIIQ',0,2,0,42)
                stages.extend([(7,1,frame,NONE,pin),(7,2,frame,NONE,pout)])
        return stages

    def test_payload_values_lengths_and_conditions(self):
        payloads=initialization_payloads()
        ids=[(5,1,None),(5,2,None),(6,1,None),(6,2,None),(7,1,None),(7,2,1),(7,2,1)]
        values=[tf.decode_payload(s,k,p,n) for (s,k,n),p in zip(ids,payloads)]
        self.assertEqual(values[0],dict(first=True,N=1,mean_acc=[0]*3,mean_gyr=[0]*3,m=1,recs=[9]))
        self.assertEqual(values[1],dict(mean_acc=[1,2,3],mean_gyr=[4,5,6],first=False,N=102,need_init=False))
        self.assertEqual(values[2]['state'],state_fixture());self.assertEqual(values[2]['gravity_norm'],9.75)
        self.assertEqual(values[3]['cov'],[[100*r+c+0.25 for c in range(30)] for r in range(30)])
        self.assertEqual(values[3]['branch'],2);self.assertFalse(values[3]['state_bad']);self.assertFalse(values[3]['cov_bad'])
        self.assertEqual(values[4]['points'],[[1,2,3,4,5]]);self.assertEqual(values[4]['accumulated'],17)
        self.assertEqual(values[5],dict(points=[[1,2,3,4]],created=False))
        self.assertEqual(values[6],dict(points=[[1,2,3,4]],created=True,first_pid=0,inserted=18,evicted=[([-1,2,-3],4)],hash=42))
        for (s,k,n),p in zip(ids,payloads):
            for bad in (p[:-1],p[:-4],p+b'\0'):
                with self.subTest(stage=s,kind=k,length=len(bad)):
                    with self.assertRaises(ValueError):tf.decode_payload(s,k,bad,n)
        for s,k,n,p in [(5,1,None,b'\2'+payloads[0][1:]),(5,2,None,payloads[1][:-1]+b'\2'),
                         (6,2,None,b'\3'+payloads[3][1:]),(7,2,1,payloads[5][:-1]+b'\2'),
                         (7,2,1,payloads[5]+struct.pack('<IIIQ',0,1,0,42)),
                         (7,2,1,payloads[6][:16]+b'\0'+payloads[6][17:])]:
            with self.assertRaises(ValueError):tf.decode_payload(s,k,p,n)

    def test_nonfinite_flags_are_recomputed(self):
        good=initialization_payloads()[3]
        for offset,value in [(1+41*8,float('nan')),(1+336+899*8,float('inf'))]:
            bad=bytearray(good);struct.pack_into('<d',bad,offset,value)
            with self.assertRaisesRegex(ValueError,'nonfinite'):tf.decode_payload(6,2,bad)
            bad[-2 if offset<337 else -1]=1
            d=tf.decode_payload(6,2,bad)
            self.assertEqual((d['state_bad'],d['cov_bad']),(offset<337,offset>=337))

    def test_order_presence_and_accumulation(self):
        stages=self.stages();self.check_stages(stages)
        def index(s,k,frame):return next(i for i,x in enumerate(stages) if x[:3]==(s,k,frame))
        cases=[]
        # 必須の各対の欠落。
        for s,frame in [(5,1),(6,1),(7,1),(7,2),(4,0)]:
            bad=stages[:index(6,1,1)] if s==6 else [x for x in stages if not(x[0]==s and x[2]==frame)]
            cases.append(('missing S'+{4:'2b',5:'3a',6:'3b',7:'3c'}[s], ('S3a missing before S2b' if s==5 else 'frame missing S2b' if s==4 else 'frame missing S3b' if s==6 else 'frame missing S3c'),bad))
        for s in (4,5,6,7):
            i=next(i for i,x in enumerate(stages) if x[:2]==(s,2))
            cases.append(('OUT', 'IN must be immediately followed',stages[:i]+stages[i+1:]))
        i=index(4,1,0)
        cases.append(('S1a before S2b','frame missing S2b',stages[:i]+[(1,3,NONE,NONE,struct.pack('<IBB',3,0,1))]+stages[i:i+2]))
        cases.append(('S2a before S2b','frame missing S2b',stages[:i]+[(3,2,NONE,NONE,struct.pack('<II',3,0))]+stages[i:i+2]))
        # S3b重複、S3c→S3b逆転、地図作成後のS3c。
        b=index(6,1,1);c=index(7,1,1)
        cases.append(('duplicate S3b','S3b presence / order',stages[:c]+stages[b:b+2]+stages[c:]))
        cases.append(('S3c before S3b','S3c presence / order',stages[:b]+stages[c:c+2]+stages[b:c]+stages[c+2:]))
        cases.append(('duplicate S3c','S3c presence / order',stages+stages[-2:]))
        # 別フレームでも、地図作成後にはS3cがない。
        sync=struct.pack('<IIddBBI4I',3,3,4,4.01,0,0,0,NONE,NONE,NONE,0)
        reception=[(3,2,NONE,NONE,struct.pack('<II5fI',3,1,1,2,3,4,5,0)),
                   (1,3,NONE,NONE,struct.pack('<IBB',3,1,0))]
        extra=reception+[(2,3,3,NONE,sync)]+ReviewFormatTests().pair(3)
        cin=stages[-2][4][:-4]+struct.pack('<I',2)
        cases.append(('S3c after map creation','S3c presence / order',stages+extra+[(7,1,3,NONE,cin),(7,2,3,NONE,struct.pack('<4fB',1,2,3,4,0))]))
        # S3bの全体で1回という制限は、別フレームでも課す。
        repeated=list(extra)
        repeated.extend((s,k,3,g,p) for s,k,f,g,p in stages[b:b+2])
        cases.append(('S3b in another frame','S3b presence / order',stages+repeated))
        # need_init偽のフレームにS3a、累積IMU 0のフレームにS3a。
        a=index(5,1,1)
        for frame in (0,2):
            i=index(4,1,frame);pair=[(s,k,frame,g,p) for s,k,f,g,p in stages[a:a+2]]
            cases.append(('unexpected S3a','S3a presence / order',stages[:i]+pair+stages[i:]))
        # m、入口初期値、S3c累積数、挿入数、最初のpid。
        for s,k,frame,offset,fmt,value,label in [
                (5,1,1,53,'I',0,'S3a'),(5,1,1,0,'B',0,'S3a'),
                (5,1,1,1,'i',2,'S3a'),(5,1,1,5,'d',-0.0,'S3a'),
                (5,1,1,29,'d',1,'S3a'),(7,1,2,360,'I',0,'S3c'),
                (7,2,2,17,'I',1,'S3c'),(7,2,2,21,'I',1,'S3c')]:
            i=index(s,k,frame);bad=list(stages);p=bytearray(bad[i][4]);struct.pack_into('<'+fmt,p,offset,value)
            if s==5 and offset==53:p=p[:-4]
            bad[i]=(*bad[i][:4],bytes(p))
            message=('S3a cumulative IMU count' if s==5 and offset==53 else 'S3a continuity' if s==5 else 'S3c accumulated point count' if k==1 else 'S3c insertion count / first pid')
            cases.append((label,message,bad))
        for label,message,bad in cases:
            with self.subTest(rule=label,records=len(bad)):
                with self.assertRaisesRegex(ValueError,message):self.check_stages(bad)

    def test_entry_continuity_and_abnormal_terminal(self):
        stages=self.stages();a=next(i for i,x in enumerate(stages) if x[:2]==(5,1));out=stages[a+1][4]
        # 直前の出口から継続するもう1回の初期化。
        second=struct.pack('<Bi',0,2)+out[:48]+struct.pack('<II',1,0)
        stages[a+1]=(5,2,1,NONE,out[:-1]+b'\1')
        stages=[x for x in stages if x[0]!=6 and x[0]!=7]
        frame2=next(i for i,x in enumerate(stages) if x[:3]==(2,3,2));p=bytearray(stages[frame2][4]);p[24]=1;stages[frame2]=(*stages[frame2][:4],bytes(p))
        stages[frame2+1:frame2+1]=[(5,1,2,NONE,second),(5,2,2,NONE,out[:-1]+b'\1')]
        self.check_stages(stages)
        for offset in (0,1,5,29):
            bad=list(stages);i=frame2+1;p=bytearray(second);p[offset]^=1;bad[i]=(*bad[i][:4],bytes(p))
            with self.assertRaisesRegex(ValueError,'S3a continuity'):self.check_stages(bad)
        for s,k in ((5,1),(6,1),(7,1)):
            good=self.stages();i=next(i for i,x in enumerate(good) if x[:2]==(s,k))
            for reason in (1,2):self.check_stages(good[:i+1],reason)
            with self.assertRaises(ValueError):self.check_stages(good[:i+1])

    def test_need_init_transition(self):
        stages=self.stages()
        # 初期化が終わらない出口の後に、次のS1bだけが偽になる。
        pending=[]
        for s,k,f,g,p in stages:
            if s in (6,7):continue
            if s==5 and k==2:p=p[:-1]+b'\1'
            pending.append((s,k,f,g,p))
        # 初期値は真。受信・S2bが揃っていても全フレーム偽では通さない。
        false=[]
        for s,k,f,g,p in stages:
            if s in (5,6,7):continue
            if s==2:
                p=bytearray(p);p[24]=0
                if f==1:p=p[:26]+struct.pack('<I4I',0,NONE,NONE,NONE,0)
                p=bytes(p)
            false.append((s,k,f,g,p))
        for label,bad in [('true OUT to false S1b',pending),('all false',false)]:
            with self.subTest(case=label):
                with self.assertRaisesRegex(ValueError,'S1b need_init transition'):self.check_stages(bad)

    def test_missing_initialization_and_unread_stage(self):
        stages=self.stages();b=next(i for i,x in enumerate(stages) if x[:2]==(6,1))
        with self.assertRaisesRegex(ValueError,'frame missing S3b'):self.check_stages(stages[:b])
        first=next(i for i,x in enumerate(stages) if x[0]==2)
        for stage in (8,9,12,15):
            with self.subTest(stage=stage):
                with self.assertRaisesRegex(ValueError,'frame missing S2b'):
                    self.check_stages(stages[:first+1]+[(stage,1,0,0,b'')],reason=1)

    def test_initialization_frame_cannot_continue(self):
        stages=self.stages()
        endings=[next(i for i,x in enumerate(stages) if x[:3]==(4,2,0)),
                 next(i for i,x in enumerate(stages) if x[:3]==(7,2,1)),len(stages)-1]
        for frame,end in enumerate(endings):
            with self.subTest(frame=frame):
                with self.assertRaisesRegex(ValueError,'initialization frame cannot enter stage >=8'):
                    self.check_stages(stages[:end+1]+[(8,1,frame,0,b'unread')])
        reception=[(3,2,NONE,NONE,struct.pack('<II5fI',3,1,1,2,3,4,5,0)),
                   (1,3,NONE,NONE,struct.pack('<IBB',3,1,0))]
        sync=struct.pack('<IIddBBI4I',3,3,4,4.01,0,0,0,NONE,NONE,NONE,0)
        next_frame=reception+[(2,3,3,NONE,sync)]+ReviewFormatTests().pair(3)
        self.check_stages(stages+next_frame+[(s,k,3,0,p) for s,k,p in group_payloads()]+frame_tail(3))
        # 次の受信の後はフレーム外なので、組の段階は不正。
        for stage in range(8,13):
            with self.assertRaisesRegex(ValueError,'outside frame'):
                self.check_stages(stages+reception+[(stage,1,3,0,b'')])

    def test_divergence_s3b_identifiers_and_order(self):
        b=(6,2,0,NONE,bytes(2))
        self.assertEqual(tf.check(io.BytesIO(StageTests().wire([b,(9,2,0,0,bytes(2))],1)))[1],2)
        for bad in [(6,2,NONE,NONE,bytes(2)),(6,2,0,0,bytes(2))]:
            with self.subTest(identifiers=bad[:4]):
                with self.assertRaisesRegex(ValueError,'S3b divergence identifiers'):
                    tf.check(io.BytesIO(StageTests().wire([bad],1)))
        for stage in (9,10,11,12,13):
            with self.subTest(stage=stage):
                with self.assertRaisesRegex(ValueError,'S3b divergence order'):
                    tf.check(io.BytesIO(StageTests().wire([(stage,2,0,0,bytes(2)),b],1)))

    def test_s3a_none_rec(self):
        stages=self.stages();i=next(i for i,x in enumerate(stages) if x[:2]==(5,1))
        p=bytearray(stages[i][4]);struct.pack_into('<I',p,57,NONE);stages[i]=(*stages[i][:4],bytes(p))
        with self.assertRaisesRegex(ValueError,'S3a rec is NONE'):self.check_stages(stages)

    def test_sync_cannot_reference_empty_lidar(self):
        stages=[(3,2,NONE,NONE,struct.pack('<II',0,0)),
                (1,3,NONE,NONE,struct.pack('<IBB',0,1,2))]+lidar_receptions(1)
        # 受理LiDARはrec=1。S1bは空で捨てたrec=0を指す。
        stages[-2]=(3,2,NONE,NONE,struct.pack('<II5fI',1,1,1,2,3,4,5,0))
        stages[-1]=(1,3,NONE,NONE,struct.pack('<IBB',1,1,0))
        sync=struct.pack('<IIddBB4dI4I',0,1,1,1.01,1,1,9.81,0,0,-9.81,0,NONE,NONE,NONE,0)
        stages+=[(2,3,0,NONE,sync)]+ReviewFormatTests().pair(assignment=(),points=())
        with self.assertRaisesRegex(ValueError,'S1b lidar_rec is not the accepted LiDAR prefix'):self.check_stages(stages)

    def test_sync_sources_and_divergence_uniqueness(self):
        stages=self.stages();i=next(i for i,x in enumerate(stages) if x[0]==2)
        for offset,value in ((0,9),(4,1)):
            bad=list(stages);p=bytearray(bad[i][4]);struct.pack_into('<I',p,offset,value);bad[i]=(*bad[i][:4],bytes(p))
            with self.assertRaisesRegex(ValueError,'S1b'):self.check_stages(bad)
        no_input=[x for x in stages if x[0] not in (1,3)]
        with self.assertRaisesRegex(ValueError,'S1b'):self.check_stages(no_input)
        imu_instead=[(1,3,NONE,NONE,struct.pack('<IBBII6d',0,0,0,0,0,*([0]*6)))]+stages[2:]
        with self.assertRaisesRegex(ValueError,'S1b'):self.check_stages(imu_instead)
        bad=list(stages);j=next(i for i,x in enumerate(bad) if x[:3]==(2,3,1));p=bytearray(bad[j][4]);struct.pack_into('<I',p,0,0);bad[j]=(*bad[j][:4],bytes(p))
        with self.assertRaisesRegex(ValueError,'S1b'):self.check_stages(bad)
        divergence=[(6,2,0,NONE,bytes(2))]*2
        with self.assertRaisesRegex(ValueError,'S3b'):tf.check(io.BytesIO(StageTests().wire(divergence,1)))

    def test_map_reconstruction_independent_lru(self):
        xyz=[(0.1,0,0),(1.1,0,0),(0.2,0,0),(2.1,0,0),(3.1,0,0)]
        expected=struct.pack('<iiiIIiiiII',3,0,0,1,4,2,0,0,1,3)
        summary,evicted=sources.reconstruct_map(xyz,1.0,capacity=3)
        self.assertEqual(summary,expected);self.assertEqual(tf.xxhash64(summary),tf.xxhash64(expected))
        self.assertEqual(evicted,[([1,0,0],1),([0,0,0],2)])
        summary,evicted=sources.reconstruct_map(xyz,1.0,capacity=2)
        self.assertEqual(summary,struct.pack('<iiiII',3,0,0,1,4))
        self.assertEqual(evicted,[([0,0,0],1),([1,0,0],1),([0,0,0],1),([2,0,0],1)])
        # 負の格子とf32乗算の丸めを検出する境界。
        summary,_=sources.reconstruct_map([(-0.1,0,0),(0.99999999,0,0)],1.0)
        self.assertEqual(summary,struct.pack('<iiiIIiiiII',1,0,0,1,1,-1,0,0,1,0))
        summary,_=sources.reconstruct_map([(1,0,0)],0.1)
        self.assertEqual(summary,struct.pack('<iiiII',10,0,0,1,0))
        # f32逆数なら11、f64の逆数のままなら10となる境界。
        summary,_=sources.reconstruct_map([(3.299999952316284,0,0)],0.3)
        self.assertEqual(summary,struct.pack('<iiiII',11,0,0,1,0))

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
        self.check(header(1)+record(stage=6, kind=2, call=4, frame=0, payload=bytes(2))
                   +record(call=9, payload=b'\0'+struct.pack('<I', 1)))
        self.check(header(1)+record(call=NONE, payload=b'\2'+bytes(4)))

    def test_full_calls_start_at_zero_and_are_contiguous(self):
        records=[record(stage=1,kind=3,call=i,payload=struct.pack('<IBB',i,0,1)) for i in range(3)]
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
        prefix=lidar_receptions(2)
        sync=struct.pack('<IIddBB4dI4I',0,1,1.25,2.5,1,1,9.81,0,0,-9.81,0,NONE,NONE,NONE,0)
        vin=struct.pack('<IQ',0,tf.xxhash64(b''));vout=struct.pack('<III',0,1,1)
        stages=[(2,3,0,NONE,sync),(4,1,0,NONE,vin),(4,2,0,NONE,vout)]
        tf.check(io.BytesIO(self.wire(prefix+stages)))
        for index,change in [(0,(2,3,1,NONE,sync)),(0,(2,3,0,0,sync)),
                             (1,(4,1,1,NONE,vin)),(2,(4,2,1,NONE,vout)),
                             (2,(4,2,0,NONE,vout+bytes(4))),
                             (0,(2,3,0,NONE,sync[:24]+bytes([2])+sync[25:])),
                             (0,(2,3,0,NONE,sync[:25]+bytes([0])+sync[26:]))]:
            bad=list(stages);bad[index]=change
            with self.subTest(index=index,change=change):
                with self.assertRaises(ValueError):tf.check(io.BytesIO(self.wire(prefix+bad)))
        for bad in (stages[:2],stages[:1]+stages[2:],stages+stages[:1]):
            with self.assertRaises(ValueError):tf.check(io.BytesIO(self.wire(prefix+bad)))
        for typ,result in [(2,0),(0,3)]:
            with self.assertRaises(ValueError):
                tf.check(io.BytesIO(self.wire([(1,3,NONE,NONE,struct.pack('<IBB',2,typ,result))])))


class ReviewFormatTests(unittest.TestCase):
    def wire(self,stages):
        # 元の異常系が S1a 欠落ではなく、それぞれの対象で落ちるようにする。
        prefix=lidar_receptions(2) if any(s[0]==2 for s in stages) else []
        return StageTests.wire(self,prefix+stages)
    def frame(self, number=0, first=None, added=0, added_first=4, front=NONE, count=0, need_init=True):
        if first is None:first=number==0
        p=struct.pack('<IIddBB',number,1,1.25,2.5,need_init,first)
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
            tf.check(io.BytesIO(self.wire([self.frame(added=1,added_first=0,need_init=False)]+self.pair())))

    def test_abnormal_terminal_allows_interrupted_stage(self):
        for stages in ([(3,2,NONE,NONE,struct.pack('<II',0,0))],
                       [self.frame()],[self.frame()]+self.pair()[:1]):
            for reason in (0,1,2):
                size=len(stages)+(4 if any(s[0]==2 for s in stages) else 0)
                wire=self.wire(stages)[:-23]+record(call=size,payload=struct.pack('<BI',reason,size))
                with self.subTest(stages=stages,reason=reason):
                    if reason==0:
                        with self.assertRaises(ValueError):tf.check(io.BytesIO(wire))
                    else:self.assertEqual(tf.check(io.BytesIO(wire))[2],reason)


class SourceTests(unittest.TestCase):
    def initialization_prefix(self,paths,broken=None,sample_count=101):
        extra=int(sample_count==97);shift=sample_count+2+extra
        # 元の点・写像の契約を保ち、その前に独立した初期化フレームを置く。
        f=io.BytesIO(paths[0].read_bytes());tf.read_header(f);body=[]
        while True:
            s,k,call,frame,g,n=struct.unpack('<BBIIII',tf.exact(f,18));p=tf.exact(f,n)
            if s==255:break
            if s in (1,3):p=struct.pack('<I',struct.unpack_from('<I',p)[0]+shift)+p[4:]
            elif s==2:
                lidar,trigger=struct.unpack_from('<II',p);p=struct.pack('<II',lidar+shift,trigger+shift)+p[8:]
                if p[25]:p=p[:25]+b'\0'+p[58:]
            body.append((s,k,frame+2+extra if frame!=NONE else NONE,g,p))
        raw=struct.pack('<5f',1,2,3,4,5)
        imu_head=struct.pack('<III',0,0,250000000)+string('imu')
        # 101件の異なる入力。期待値の計算順はIMU_initの逐次f64加算。
        imu_messages=[];stages=[];acc=[4.0,5.0,6.0];gyr=[1.0,2.0,3.0];samples=[]
        for i in range(sample_count):
            rec=i if i<2 else i+1
            angular=[((-1)**(i+j))*((i*i*17+j*31)%101+0.193482716)/(j+3.7) for j in range(3)]
            acceleration=[((i*29+j*13)%97-43.298147)/(j+1.9) for j in range(3)]
            message=imu_head+struct.pack('<4d',0,0,0,1)+bytes(72)+struct.pack('<3d',*angular)+bytes(72)+struct.pack('<3d',*acceleration)+bytes(72)
            imu_messages.append((1,0,250000000,message))
            stages.append((1,3,NONE,NONE,struct.pack('<IBBII6d',rec,0,0,0,250000000,*angular,*acceleration)))
            samples.append((angular,acceleration))
        lidar=struct.pack('<III',0,0,500000000)+string('lidar')+struct.pack('<QIB3xI',0,1,0,1)+struct.pack('<IfffBBB',0,1,2,3,4,0,0)
        gyr=list(samples[0][0]);acc=list(samples[0][1])
        for i,(angular,acceleration) in enumerate(samples[:2]):
            acc=[a+(v-a)/(i+1) for a,v in zip(acc,acceleration)]
            gyr=[a+(v-a)/(i+1) for a,v in zip(gyr,angular)]
        first_out=struct.pack('<6dBiB',*acc,*gyr,0,3,1)
        early=[(3,2,NONE,NONE,struct.pack('<II',2,1)+raw+bytes(4)),
               (1,3,NONE,NONE,struct.pack('<IBB',2,1,0)),
               (2,3,0,NONE,struct.pack('<IIddBB4dII4I',2,2,0.5,0.505,1,1,9.81,0,0,-9.81,2,0,NONE,NONE,NONE,0)),
               (5,1,0,NONE,struct.pack('<Bi6dIII',1,1,*([0]*6),2,0,1)),(5,2,0,NONE,first_out),
               (4,1,0,NONE,struct.pack('<IQ',0,tf.xxhash64(b''))),
               (4,2,0,NONE,struct.pack('<III',0,1,1))]
        if broken=='empty_inlet':
            early[-2]=(4,1,0,NONE,struct.pack('<IQ',1,tf.xxhash64(raw)))
            early[-1]=(4,2,0,NONE,struct.pack('<I',1)+raw+struct.pack('<III',1,1,0))
        stages=stages[:2]+early+stages[2:]
        stages.extend([(3,2,NONE,NONE,struct.pack('<II',sample_count+1,1)+raw+bytes(4)),
                       (1,3,NONE,NONE,struct.pack('<IBB',sample_count+1,1,0))])
        sync=struct.pack('<IIddBBII4I',sample_count+1,sample_count+1,0.5,0.505,1,0,sample_count-2,3,NONE,NONE,NONE,0)
        ain=struct.pack('<Bi',0,3)+first_out[:48]+struct.pack('<I'+'I'*sample_count,sample_count,0,1,*range(3,sample_count+1))
        for i,(angular,acceleration) in enumerate(samples):
            acc=[a+(v-a)/(i+3) for a,v in zip(acc,acceleration)]
            gyr=[a+(v-a)/(i+3) for a,v in zip(gyr,angular)]
        aout=struct.pack('<6dBiB',*acc,*gyr,0,sample_count+3,extra)
        if extra:
            stages.extend([(2,3,1,NONE,sync),(5,1,1,NONE,ain),(5,2,1,NONE,aout),
                           (4,1,1,NONE,struct.pack('<IQ',0,tf.xxhash64(b''))),
                           (4,2,1,NONE,struct.pack('<III',0,1,1)),
                           (3,2,NONE,NONE,struct.pack('<II',sample_count+2,1)+raw+bytes(4)),
                           (1,3,NONE,NONE,struct.pack('<IBB',sample_count+2,1,0))])
            sync=struct.pack('<IIddBBI4I',sample_count+2,sample_count+2,0.5,0.505,1,0,0,NONE,NONE,NONE,0)
            ain=struct.pack('<Bi',0,sample_count+3)+aout[:48]+struct.pack('<I'+'I'*sample_count,sample_count,0,1,*range(3,sample_count+1))
            for i,(angular,acceleration) in enumerate(samples):
                acc=[a+(v-a)/(sample_count+3+i) for a,v in zip(acc,acceleration)]
                gyr=[a+(v-a)/(sample_count+3+i) for a,v in zip(gyr,angular)]
            aout=struct.pack('<6dBiB',*acc,*gyr,0,2*sample_count+3,0)
        state=[0.0]*42;state[3:12]=[1,0,0,0,1,0,0,0,1];state[12:21]=state[3:12];state[33:36]=[0,0,-9.81]
        state=struct.pack('<42d',*state);cov=struct.pack('<900d',*(100*r+c+0.25 for r in range(30) for c in range(30)))
        bout=b'\0'+state+cov+b'\0\0'
        binlet=struct.pack('<4d',*acc,9.81)+state+struct.pack('<Q',tf.xxhash64(cov))
        cin=state+struct.pack('<I',1)+raw+bytes(4)
        # resolution=2: (1,2,3) はキー (0,1,1)、pid=0。
        cout=struct.pack('<4fBIIIQ',1,2,3,4,1,0,1,0,tf.xxhash64(struct.pack('<iiiII',0,1,1,1,0)))
        if broken=='s3a_value':aout=struct.pack('<d',acc[0]+1)+aout[8:]
        if broken=='s3a_rec':ain=ain[:-4]+struct.pack('<I',99)
        if broken=='s3b_mean':binlet=struct.pack('<d',acc[0]+1)+binlet[8:]
        if broken=='s3b_gravity':binlet=binlet[:24]+struct.pack('<d',9.5)+binlet[32:]
        if broken=='s3b_state':
            bout=bout[:1]+struct.pack('<d',1)+bout[9:];cin=bout[1:337]+cin[336:]
        if broken=='s3b_cov':bout=bout[:337]+struct.pack('<d',1)+bout[345:]
        if broken=='s3b_rotation':
            bout=bout[:25]+struct.pack('<d',0)+bout[33:];cin=bout[1:337]+cin[336:]
        if broken=='s3c_state':cin=struct.pack('<d',1)+cin[8:]
        if broken=='s3c_point':cin=cin[:340]+struct.pack('<f',1.5)+cin[344:]
        if broken=='first_pid':cout=cout[:17]+struct.pack('<I',1)+cout[21:]
        if broken=='evicted':cout=cout[:25]+struct.pack('<IiiiI',1,1,2,3,1)+cout[-8:]
        if broken=='map_hash':cout=cout[:-8]+struct.pack('<Q',0)
        stages.extend([(2,3,1+extra,NONE,sync),(5,1,1+extra,NONE,ain),(5,2,1+extra,NONE,aout),
                       (4,1,1+extra,NONE,struct.pack('<IQ',1,tf.xxhash64(raw))),
                       (4,2,1+extra,NONE,struct.pack('<I',1)+raw+struct.pack('<III',1,1,0)),
                       (6,1,1+extra,NONE,binlet),(6,2,1+extra,NONE,bout),(7,1,1+extra,NONE,cin),(7,2,1+extra,NONE,cout)])
        complete=[];first=True;s7_start=0
        for item in body:
            complete.append(item)
            if item[:2]==(4,2):
                # This fixture has one point per curvature group.
                n=struct.unpack_from('<I',item[4])[0]
                complete.extend(synthetic_groups(item[2],[1]*n,first,s7_start));first=False;s7_start+=n
        paths[0].write_bytes(StageTests().wire(stages+complete))
        plin=b'PLIOIN01'+struct.pack('<II',1,0)
        for kind,sec,nsec,message in imu_messages[:2]+[(3,0,500000000,lidar)]+imu_messages[2:]+[(3,0,500000000,lidar)]*(1+extra)+list(sources.plin(paths[1])):
            plin+=struct.pack('<B3xIIIII',kind,sec,nsec,sec,nsec,len(message))+message
        paths[1].write_bytes(plin)
        text=paths[2].read_text()
        text=re.sub(r'imu=(\d+)',lambda m:'imu='+str(int(m[1])+sample_count),text)
        text=re.sub(r'lidar=(\d+)',lambda m:'lidar='+str(int(m[1])+2+extra),text);paths[2].write_text(text)
        dump=paths[3].read_bytes();f=io.BytesIO(dump);dump=struct.pack('<II',2,1)+raw+struct.pack('<II',sample_count+1,1)+raw
        if extra:dump+=struct.pack('<II',sample_count+2,1)+raw
        while f.tell()<len(f.getvalue()):
            rec,n=struct.unpack('<II',tf.exact(f,8));dump+=struct.pack('<II',rec+shift,n)+tf.exact(f,20*n)
        paths[3].write_bytes(dump)
        config=paths[0].parent/'canonical.yaml';config.write_text('init_map_size: 1\nmapping:\n  ivox_grid_resolution: 2.0\n  extrinsic_est_en: false\n  gravity: [0, 0, -9.81]\n')
        return paths+[config]

    def make_files(self, directory, broken=None, initialize=True,sample_count=101):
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
        return self.initialization_prefix(paths,broken,sample_count) if initialize else paths

    def test_independent_sources_and_single_corruptions(self):
        with tempfile.TemporaryDirectory() as directory,contextlib.redirect_stdout(io.StringIO()):
            sources.check(*self.make_files(directory))
            for broken in ('rec','imu_time','imu_angular','point','index','lidar_rec','begin',
                           'output_count','assignment','records','loop_back'):
                with self.subTest(broken=broken):
                    with self.assertRaises(ValueError):sources.check(*self.make_files(directory,broken))

    def make_two_frames(self,directory,broken=None):
        paths=self.make_files(directory,initialize=False)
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
        return self.initialization_prefix(paths)

    def test_two_frames_inlet_trigger_and_independent_end(self):
        with tempfile.TemporaryDirectory() as directory,contextlib.redirect_stdout(io.StringIO()):
            sources.check(*self.make_two_frames(directory))
            for broken in ('input_hash','input_count','trigger','end_and_cloud'):
                with self.subTest(broken=broken):
                    with self.assertRaises(ValueError):sources.check(*self.make_two_frames(directory,broken))

    def test_initialization_sources_single_corruptions(self):
        with tempfile.TemporaryDirectory() as directory,contextlib.redirect_stdout(io.StringIO()):
            sources.check(*self.make_files(directory))
            for broken in ('empty_inlet','s3a_value','s3a_rec','s3b_mean','s3b_gravity','s3b_state','s3b_cov',
                           's3b_rotation','s3c_state','s3c_point','first_pid','evicted','map_hash'):
                with self.subTest(broken=broken):
                    with self.assertRaises(ValueError):sources.check(*self.make_files(directory,broken))

    def test_s3b_unchanged_fields(self):
        fields={'pos':0,'offset_R_L_I':12,'offset_T_L_I':21,'vel':24,
                'omg':27,'gravity':33,'bg':36,'ba':39}
        checked=0
        with tempfile.TemporaryDirectory() as directory,contextlib.redirect_stdout(io.StringIO()):
            for name,component in fields.items():
                paths=self.make_files(directory);stages=read_stages(paths[0])
                b=next(i for i,x in enumerate(stages) if x[:2]==(6,2))
                c=next(i for i,x in enumerate(stages) if x[:2]==(7,1))
                payload=bytearray(stages[b][4]);offset=1+8*component
                value=struct.unpack_from('<d',payload,offset)[0]
                struct.pack_into('<d',payload,offset,value+0.125)
                stages[b]=(*stages[b][:4],bytes(payload))
                stages[c]=(*stages[c][:4],bytes(payload[1:337])+stages[c][4][336:])
                paths[0].write_bytes(StageTests().wire(stages))
                with self.subTest(field=name):
                    with self.assertRaisesRegex(ValueError,'S3b unchanged state'):sources.check(*paths)
                checked+=1
        self.assertEqual(checked,8)

    def test_s3b_rotation_and_covariance(self):
        with tempfile.TemporaryDirectory() as directory,contextlib.redirect_stdout(io.StringIO()):
            for case,message in [('covariance','S3b unchanged covariance'),
                                 ('identity','S3b identity rotation'),('Exp','S3b Exp rotation')]:
                paths=self.make_files(directory);stages=read_stages(paths[0])
                b=next(i for i,x in enumerate(stages) if x[:2]==(6,2))
                c=next(i for i,x in enumerate(stages) if x[:2]==(7,1))
                payload=bytearray(stages[b][4])
                if case=='covariance':struct.pack_into('<d',payload,337,1)
                elif case=='identity':struct.pack_into('<d',payload,25,0)
                else:payload[0]=2  # rotはINと同じ単位行列のまま。
                stages[b]=(*stages[b][:4],bytes(payload))
                stages[c]=(*stages[c][:4],bytes(payload[1:337])+stages[c][4][336:])
                paths[0].write_bytes(StageTests().wire(stages))
                with self.subTest(case=case):
                    with self.assertRaisesRegex(ValueError,message):sources.check(*paths)

    def test_s3b_input_gravity(self):
        with tempfile.TemporaryDirectory() as directory,contextlib.redirect_stdout(io.StringIO()):
            paths=self.make_files(directory);stages=read_stages(paths[0])
            # STATEのgravityだけ+0から-0にし、後段も同じビットに揃える。
            for i,(s,k,f,g,p) in enumerate(stages):
                if (s,k)==(6,1):offset=32+33*8
                elif (s,k)==(6,2):offset=1+33*8
                elif (s,k)==(7,1):offset=33*8
                else:continue
                p=bytearray(p);struct.pack_into('<d',p,offset,-0.0);stages[i]=(s,k,f,g,bytes(p))
            paths[0].write_bytes(StageTests().wire(stages))
            with self.assertRaisesRegex(ValueError,'S3b gravity vector'):sources.check(*paths)

    def test_imu_added_prefix(self):
        with tempfile.TemporaryDirectory() as directory,contextlib.redirect_stdout(io.StringIO()):
            for gap in ('first','later'):
                paths=self.make_files(directory);stages=read_stages(paths[0])
                if gap=='first':
                    i=next(i for i,x in enumerate(stages) if x[0]==1 and struct.unpack_from('<I',x[4])[0]==3)
                    imu=stages.pop(i);j=next(i for i,x in enumerate(stages) if x[0]==2);stages.insert(j,imu)
                first_recs=[1,3] if gap=='first' else [0,1]
                samples={d['rec']:d for x in stages if x[0]==1 for d in [tf.decode_payload(1,3,x[4])] if d['type']==0 and d['result']==0}
                acc=gyr=None;N=1;first=True
                for i,(s,k,f,g,p) in enumerate(stages):
                    if s==2 and f in (0,1):
                        p=bytearray(p)
                        if f==0 and gap=='first':
                            struct.pack_into('<I',p,4,3);struct.pack_into('<II',p,58,2,1)
                        if f==1:struct.pack_into('<II',p,26,98,4)
                        p=bytes(p)
                    elif (s,k)==(5,1):
                        recs=first_recs if f==0 else first_recs+list(range(4,102))
                        p=struct.pack('<Bi6dI',first,N,*(acc if acc is not None else [0]*3),*(gyr if gyr is not None else [0]*3),len(recs))+struct.pack('<'+'I'*len(recs),*recs)
                        if first:
                            acc=list(samples[recs[0]]['acceleration']);gyr=list(samples[recs[0]]['angular']);first=False
                        for rec in recs:
                            acc=[a+(v-a)/N for a,v in zip(acc,samples[rec]['acceleration'])]
                            gyr=[a+(v-a)/N for a,v in zip(gyr,samples[rec]['angular'])];N+=1
                    elif (s,k)==(5,2):p=struct.pack('<6dBiB',*acc,*gyr,False,N,N<=100)
                    elif (s,k)==(6,1):p=struct.pack('<3d',*acc)+p[24:]
                    stages[i]=(s,k,f,g,p)
                paths[0].write_bytes(StageTests().wire(stages))
                with paths[0].open('rb') as f:tf.check(f)
                with self.subTest(gap=gap):
                    with self.assertRaisesRegex(ValueError,'S1b added IMU is not the accepted prefix'):sources.check(*paths)

    def test_s3b_initial_state(self):
        fields={'pos':0,'vel':24,'omg':27,'acc':30,'bg':36,'ba':39,
                'rot':3,'offset_R_L_I':12,'offset_T_L_I':21}
        checked=0
        with tempfile.TemporaryDirectory() as directory,contextlib.redirect_stdout(io.StringIO()):
            for name,component in fields.items():
                paths=self.make_files(directory);stages=read_stages(paths[0])
                for i,(s,k,f,g,p) in enumerate(stages):
                    if (s,k)==(6,1):offset=32+8*component
                    elif name in ('rot','acc'):continue  # S3bが変える出口は元のまま。
                    elif (s,k)==(6,2):offset=1+8*component
                    elif (s,k)==(7,1):offset=8*component
                    else:continue
                    p=bytearray(p);value=struct.unpack_from('<d',p,offset)[0]
                    struct.pack_into('<d',p,offset,value+0.125);stages[i]=(s,k,f,g,bytes(p))
                paths[0].write_bytes(StageTests().wire(stages))
                with self.subTest(field=name):
                    with self.assertRaisesRegex(ValueError,'S3b initial '+name):sources.check(*paths)
                checked+=1
        self.assertEqual(checked,9)

    def test_s3b_initial_offsets_from_config(self):
        rotation=[0,0,1,1,0,0,0,1,0];translation=[0.125,-0.25,-0.0]
        checked=0
        with tempfile.TemporaryDirectory() as directory,contextlib.redirect_stdout(io.StringIO()):
            for enabled in (False,True,None):
                paths=self.make_files(directory);stages=read_stages(paths[0])
                flag='' if enabled is None else '  extrinsic_est_en: '+str(enabled).lower()+'\n'
                paths[-1].write_text('init_map_size: 1\nmapping:\n  ivox_grid_resolution: 2.0\n'+flag+
                                    '  extrinsic_R:\n'+''.join('  - '+str(x)+'\n' for x in rotation)+
                                    '  extrinsic_T: [0.125, -0.25, -0.0]\n  gravity: [0, 0, -9.81]\n')
                if enabled is not False:
                    for i,(s,k,f,g,p) in enumerate(stages):
                        if (s,k)==(6,1):offset=32+12*8
                        elif (s,k)==(6,2):offset=1+12*8
                        elif (s,k)==(7,1):offset=12*8
                        else:continue
                        p=bytearray(p);struct.pack_into('<12d',p,offset,*rotation,*translation);stages[i]=(s,k,f,g,bytes(p))
                paths[0].write_bytes(StageTests().wire(stages));sources.check(*paths);checked+=1
                if enabled is not False:
                    for name,component in [('offset_R_L_I',12),('offset_T_L_I',23)]:
                        bad=list(stages)
                        for i,(s,k,f,g,p) in enumerate(bad):
                            if (s,k)==(6,1):offset=32+component*8
                            elif (s,k)==(6,2):offset=1+component*8
                            elif (s,k)==(7,1):offset=component*8
                            else:continue
                            p=bytearray(p)
                            # 並進の-0を+0にする負例も含め、ビット一致を課す。
                            struct.pack_into('<d',p,offset,0.0 if component==23 else 0.125);bad[i]=(s,k,f,g,bytes(p))
                        paths[0].write_bytes(StageTests().wire(bad))
                        with self.subTest(enabled=enabled,field=name):
                            with self.assertRaisesRegex(ValueError,'S3b initial '+name):sources.check(*paths)
        self.assertEqual(checked,3)

    def two_map_frames(self,directory):
        paths=self.make_two_frames(directory);stages=read_stages(paths[0])
        state=next(x[4][1:337] for x in stages if x[:2]==(6,2))
        raw=next(x[4][8:-24] for x in stages if x[0]==3 and struct.unpack_from('<I',x[4])[0]==104)
        points=list(struct.iter_unpack('<5f',raw));self.assertEqual(len(points),6)
        cells=[((2,0,0),[3,6]),((1,0,0),[2,5]),((0,0,0),[1,4]),((0,1,1),[0])]
        summary=b''.join(struct.pack('<iiiI',*key,len(pids))+struct.pack('<'+'I'*len(pids),*pids) for key,pids in cells)
        added=[]
        for s,k,f,g,p in stages:
            if s in range(8,16) and f==2:continue  # This frame now ends in S3c.
            if (s,k,f,g)==(8,1,3,0):p=b'\1'+p[1:]
            if s==13 and k==1:p=struct.pack('<I',g)+p[4:]
            if (s,k)==(7,2):p=p[:16]+b'\0'
            added.append((s,k,f,g,p))
            if (s,k,f)==(4,2,2):
                added.extend([(7,1,2,NONE,state+struct.pack('<I',6)+raw+struct.pack('<I',1)),
                              (7,2,2,NONE,b''.join(struct.pack('<4f',*point[:4]) for point in points)+struct.pack('<BIIIQ',1,0,7,0,tf.xxhash64(summary)))])
        paths[0].write_bytes(StageTests().wire(added));paths[-1].write_text('init_map_size: 2\nmapping:\n  ivox_grid_resolution: 2.0\n  extrinsic_est_en: false\n  gravity: [0, 0, -9.81]\n')
        paths[4].write_bytes(paths[4].read_bytes().splitlines(keepends=True)[1])
        return paths

    def test_s3c_two_frame_threshold_and_insertion(self):
        with tempfile.TemporaryDirectory() as directory,contextlib.redirect_stdout(io.StringIO()):
            paths=self.two_map_frames(directory);sources.check(*paths)
            outcomes=[tf.decode_payload(7,2,x[4],1 if x[2]==1 else 6)['created'] for x in read_stages(paths[0]) if x[:2]==(7,2)]
            self.assertEqual(outcomes,[False,True])
            for case,message in [('early','S3c map threshold'),('late','S3c map threshold'),('last only','S3c map summary')]:
                paths=self.two_map_frames(directory);stages=read_stages(paths[0])
                if case=='early':
                    stages=[x for x in stages if not(x[0]==7 and x[2]==2)]
                    i=next(i for i,x in enumerate(stages) if x[:2]==(7,2))
                    p=stages[i][4][:16]+struct.pack('<BIIIQ',1,0,1,0,tf.xxhash64(struct.pack('<iiiII',0,1,1,1,0)))
                else:
                    i=next(i for i,x in enumerate(stages) if x[:3]==(7,2,2));p=stages[i][4]
                    if case=='late':p=p[:96]+b'\0';stages=stages[:i+1]
                    else:
                        summary=b''.join(struct.pack('<iiiIII',key,0,0,2,*pids) for key,pids in [(2,[2,5]),(1,[1,4]),(0,[0,3])])
                        p=p[:-8]+struct.pack('<Q',tf.xxhash64(summary))
                stages[i]=(*stages[i][:4],p)
                if case=='early':
                    # The false early-map claim makes frame 2 a running frame;
                    # preserve format validity so the independent threshold wins.
                    j=next(j for j,x in enumerate(stages) if x[:3]==(4,2,2))
                    stages[j+1:j+1]=synthetic_groups(2,[1,1,1],True)
                    stages=[(a,b,f,g,b'\0'+q[1:] if (a,b,f,g)==(8,1,3,0) else
                             struct.pack('<I',g+3)+q[4:] if (a,b,f)==(13,1,3) else q) for a,b,f,g,q in stages]
                paths[0].write_bytes(StageTests().wire(stages))
                with self.subTest(case=case):
                    with self.assertRaisesRegex(ValueError,message):sources.check(*paths)

    def test_max_ini_count_boundary(self):
        checked=0
        with tempfile.TemporaryDirectory() as directory,contextlib.redirect_stdout(io.StringIO()):
            for count,boundary,need in [(97,100,True),(98,101,False)]:
                paths=self.make_files(directory,sample_count=count);sources.check(*paths)
                stages=read_stages(paths[0]);out=[(i,tf.decode_payload(5,2,x[4])) for i,x in enumerate(stages) if x[:2]==(5,2)]
                i,d=out[1];self.assertEqual((d['N'],d['need_init']),(boundary,need));checked+=1
        self.assertEqual(checked,2)

    def test_irregular_imu_distinguishes_reciprocal(self):
        with tempfile.TemporaryDirectory() as directory,contextlib.redirect_stdout(io.StringIO()):
            paths=self.make_files(directory);sources.check(*paths)
            stages=read_stages(paths[0]);samples={d['rec']:d for x in stages if x[:2]==(1,3) for d in [tf.decode_payload(1,3,x[4])] if d['type']==0 and d['result']==0}
            N=1;first=True;acc=gyr=None;checked=0;differences=0
            for s,k,f,g,p in stages:
                if (s,k)==(5,1):
                    d=tf.decode_payload(s,k,p)
                    if first:acc=list(samples[d['recs'][0]]['acceleration']);gyr=list(samples[d['recs'][0]]['angular']);first=False
                    for rec in d['recs']:
                        acc=[a+(v-a)*(1.0/N) for a,v in zip(acc,samples[rec]['acceleration'])]
                        gyr=[a+(v-a)*(1.0/N) for a,v in zip(gyr,samples[rec]['angular'])];N+=1
                elif (s,k)==(5,2):
                    differences+=struct.pack('<6d',*acc,*gyr)!=p[:48];checked+=1
            self.assertEqual(checked,2);self.assertGreaterEqual(differences,1)

    def test_overflow_cli(self):
        with tempfile.TemporaryDirectory() as directory:
            paths=self.make_files(directory);stages=read_stages(paths[0])
            i=next(i for i,x in enumerate(stages) if x[:2]==(7,2));p=bytearray(stages[i][4]);struct.pack_into('<f',p,0,float('inf'));stages[i]=(*stages[i][:4],bytes(p))
            paths[0].write_bytes(StageTests().wire(stages))
            result=subprocess.run([sys.executable,'-B',str(Path(sources.__file__)),*map(str,paths)],capture_output=True,text=True)
            self.assertEqual(result.returncode,1);self.assertRegex(result.stderr,r'^sources: .*infinity')
            self.assertNotIn('Traceback',result.stderr)

    def test_s1b_gravity_from_yaml(self):
        for vector in ('[0, 0, -9.5]','[0, 0, 9.81]'):
            with tempfile.TemporaryDirectory() as directory,contextlib.redirect_stdout(io.StringIO()):
                paths=self.make_files(directory)
                text=paths[-1].read_text().replace('gravity: [0, 0, -9.81]','gravity: '+vector)
                paths[-1].write_text(text)
                with self.assertRaisesRegex(ValueError,'S1b gravity'):sources.check(*paths)

        # Change the recorded G_m_s2 and its S3b consumer together, keeping
        # gravity itself correct: only the independent YAML norm can reject it.
        with tempfile.TemporaryDirectory() as directory,contextlib.redirect_stdout(io.StringIO()):
            paths=self.make_files(directory);stages=read_stages(paths[0])
            for i,(stage,kind,frame,grp,payload) in enumerate(stages):
                if stage==2 and tf.decode_payload(stage,kind,payload)['first']:offset=26
                elif (stage,kind)==(6,1):offset=24
                else:continue
                bad=bytearray(payload);struct.pack_into('<d',bad,offset,9.5)
                stages[i]=(stage,kind,frame,grp,bytes(bad))
            paths[0].write_bytes(StageTests().wire(stages))
            with self.assertRaisesRegex(ValueError,'S1b gravity norm'):sources.check(*paths)

    def test_yaml_required_values(self):
        with tempfile.TemporaryDirectory() as directory,contextlib.redirect_stdout(io.StringIO()):
            paths=self.make_files(directory)
            for text in ('','init_map_size: x\nmapping:\n  ivox_grid_resolution: 2\n',
                         'init_map_size: 1\nivox_grid_resolution: 2\n',
                         'init_map_size: 1\nmapping:\n  other:\n    ivox_grid_resolution: 2\n',
                         'init_map_size: 1\nmapping:\n  ivox_grid_resolution: 0\n'):
                paths[-1].write_text(text)
                with self.assertRaises(ValueError):sources.check(*paths)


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

    def test_imu_perturbations_keep_record_contract(self):
        header = b'PLIOIN01' + struct.pack('<II', 1, 0)
        imu_header = struct.pack('<III', 12, 10, 20) + string('imu')
        values = struct.pack('<37d', *([1.0] * 37))
        imu = struct.pack('<B3xIIIII', 1, 10, 25, 10, 20, len(imu_header + values)) + imu_header + values
        def lidar_at(seconds):
            payload = struct.pack('<III', 1, seconds, 0) + string('lidar')
            payload += struct.pack('<QIB3xI', 0, 1, 0, 1) + struct.pack('<IfffBBB', 0, 1, 2, 3, 4, 0, 0)
            return struct.pack('<B3xIIIII', 3, seconds, 100, seconds, 0, len(payload)) + payload
        before, after = lidar_at(9), lidar_at(11)
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / 'source.plin'
            source.write_bytes(header + before + imu + after)
            dropped, repeated, stationary, fuzzed, repeated_seed = (
                Path(directory) / f'{name}.plin'
                for name in ('dropped', 'repeated', 'stationary', 'fuzzed', 'repeated-seed')
            )
            inputs.mutate(source, dropped, 1, 'drop-imu')
            inputs.mutate(source, repeated, 1, 'duplicate-imu')
            inputs.mutate(source, stationary, 1, 'stationary-imu', acc_z=9.81)
            inputs.mutate(source, fuzzed, 1, 'fuzz-imu', seed=73)
            inputs.mutate(source, repeated_seed, 1, 'fuzz-imu', seed=73)
            self.assertEqual(dropped.read_bytes(), header + before + after)
            self.assertEqual(repeated.read_bytes(), header + before + imu + imu + after)
            values_start = len(header) + len(before) + 24 + len(imu_header)
            expected = bytearray(source.read_bytes())
            struct.pack_into('<3d', expected, values_start + 13 * 8, 0, 0, 0)
            struct.pack_into('<3d', expected, values_start + 25 * 8, 0, 0, 9.81)
            self.assertEqual(stationary.read_bytes(), expected)
            self.assertEqual(fuzzed.read_bytes(), repeated_seed.read_bytes())
            changed = [index for index, (original, mutated) in enumerate(zip(source.read_bytes(), fuzzed.read_bytes()))
                       if original != mutated]
            self.assertEqual(len(fuzzed.read_bytes()), len(source.read_bytes()))
            self.assertTrue(changed)
            self.assertLessEqual(len(changed), 8)
            self.assertIn((changed[0] - values_start) // 8, (13, 14, 15, 25, 26, 27))
            self.assertEqual((changed[0] - values_start) // 8, (changed[-1] - values_start) // 8)
            changed_again = Path(directory) / 'fuzzed-twice.plin'
            inputs.mutate(fuzzed, changed_again, 1, 'fuzz-imu', seed=73)
            self.assertNotEqual(changed_again.read_bytes(), fuzzed.read_bytes())
            invalid = Path(directory) / 'invalid.plin'
            with self.assertRaisesRegex(ValueError, 'requires IMU'):
                inputs.mutate(source, invalid, 2, 'drop-imu')
            self.assertFalse(invalid.exists())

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
                    if mode==1:self.assertGreater(count,1)
                    else:
                        records=[];f=io.BytesIO((d/name/'trace.bin').read_bytes());tf.read_header(f)
                        while True:
                            s,k,call,frame,g,n=struct.unpack('<BBIIII',tf.exact(f,18));p=tf.exact(f,n)
                            if s==255:break
                            records.append((s,k,p))
                        for stage in range(1,16):self.assertGreaterEqual(sum(s==stage for s,k,p in records),1)
                        import check_s8_s9
                        outputs,updates,_,unselected=check_s8_s9.check(d/name/'trace.bin',d/name/'odom.bin')
                        self.assertGreaterEqual(outputs,10);self.assertGreaterEqual(updates,10)
                        if name=='full-thin':self.assertGreater(unselected,0)
                        self.assertEqual([(s,k) for s,k,p in records if s==6],[(6,1),(6,2)])
                        # S3c OUTのnは直前のINから取る。
                        created=0;input_n=None
                        for s,k,p in records:
                            if s==7 and k==1:input_n=tf.decode_payload(s,k,p)['n']
                            if s==7 and k==2:created+=tf.decode_payload(s,k,p,input_n)['created']
                        self.assertEqual(created,1)
                    # Implementation instructions §3.4: the provisional PLIN must
                    # produce at least 10 odometry outputs, rather than a copied run result.
                    match=re.search(r'\bodometry=(\d+)\b',(d/name/'run.log').read_text())
                    self.assertIsNotNone(match)
                    self.assertGreaterEqual(int(match.group(1)),10)
            self.assertEqual((d/'full-no-thin/trace.bin').read_bytes(),(d/'full-repeat/trace.bin').read_bytes())
            def calls(path):
                f=io.BytesIO(path.read_bytes());h=tf.read_header(f);found=[]
                while True:
                    s,k,call,frame,g,n=struct.unpack('<BBIIII',tf.exact(f,18));p=tf.exact(f,n)
                    if s in (6,9,10,11,12,13) and k==2:
                        if s==13 and h['mode']==0:
                            details=tf.decode_payload(s,k,p,pending_n);flags=bytes([details['state_bad'],details['cov_bad']])
                        else:flags=p[-2:]
                        found.append((s,k,call,frame,g,flags))
                    if s==13 and k==1:pending_n=tf.decode_payload(s,k,p)['n']
                    if s==255:return found,call
            self.assertEqual(calls(d/'full-thin/trace.bin'),calls(d/'divergence-thin/trace.bin'))
            self.assertEqual(calls(d/'full-no-thin/trace.bin'),calls(d/'divergence-no-thin/trace.bin'))
            self.assertEqual(calls(d/'repeated-full/trace.bin'),calls(d/'repeated-divergence/trace.bin'))
            self.assertEqual(calls(d/'coarse-full/trace.bin'),calls(d/'coarse-divergence/trace.bin'))
            for mode in ('full','divergence'):
                with (d/f'coarse-{mode}'/'trace.bin').open('rb') as f:tf.check(f)
            import check_s8_s9
            outputs,updates,not_called,_=check_s8_s9.check(d/'coarse-full/trace.bin',d/'coarse-full/odom.bin')
            self.assertGreater(outputs,0);self.assertEqual(updates,0);self.assertEqual(not_called,outputs)
            tf.check(io.BytesIO((d/'repeated-full/trace.bin').read_bytes()))
            tf.check(io.BytesIO((d/'repeated-divergence/trace.bin').read_bytes()))
            zero=0;positive=0;update_last=None;pending_imu=None;expected_s5=False;before=None
            for stage,kind,frame,grp,p in read_stages(d/'repeated-full/trace.bin'):
                if stage not in range(8,13):continue
                value=tf.decode_payload(stage,kind,p)
                if (stage,kind)==(8,2):update_last=value['update_last']
                elif (stage,kind)==(9,1):
                    self.assertFalse(expected_s5);pending_imu=value
                    expected_s5=value['imu_time']-update_last>0
                elif (stage,kind)==(9,2):
                    zero+=not expected_s5;positive+=expected_s5
                elif (stage,kind)==(10,1):
                    self.assertTrue(expected_s5)
                    self.assertEqual(value['update_last'],update_last)
                    self.assertEqual((value['imu_rec'],value['imu_time']),(pending_imu['imu_rec'],pending_imu['imu_time']))
                    before=value
                elif (stage,kind)==(10,2):
                    self.assertEqual(value['dt'],before['imu_time']-before['update_last'])
                    self.assertEqual(value['update_last'],before['imu_time'])
                    update_last=value['update_last'];expected_s5=False
                elif (stage,kind)==(12,1):self.assertFalse(expected_s5)
            self.assertGreater(zero,0);self.assertGreater(positive,0)


        def test_s7_observation_failure_fixtures(self):
            results=[tf.decode_payload(13,2,(directory/f's7-failure-{i}.raw').read_bytes(),2) for i in range(4)]
            self.assertEqual([tf.s7_failure(d['details']) for d in results],[1,2,3,3])
            def reversed_failure(points):
                if any(not p['fitted'] for p in points):return 1
                if any(p['fitted'] and not p['plane'] for p in points):return 2
                return 3
            self.assertNotEqual([reversed_failure(d['details']) for d in results],[1,2,3,3])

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
            second=struct.pack('<IIddBBI4I',4,4,1.25,2.5,1,0,0,4,5,6,7)
            expected=[(1,3,NONE,struct.pack('<IBBII6d',0,0,0,12,34,1,2,3,4,5,6)),
                      (1,3,NONE,struct.pack('<IBB',1,0,1)),
                      (3,2,NONE,struct.pack('<II',2,1)+pl+struct.pack('<I',17)),
                      (1,3,NONE,struct.pack('<IBB',2,1,0)),
                      (3,2,NONE,struct.pack('<II',3,0)),(1,3,NONE,struct.pack('<IBB',3,1,2)),
                      (2,3,0,first),
                      (5,1,0,struct.pack('<Bi6dIII',1,1,*([0]*6),2,0,1)),
                      (5,2,0,struct.pack('<6dBiB',1,2,3,4,5,6,0,3,1)),
                      (4,1,0,struct.pack('<IQ',1,tf.xxhash64(pl))),
                      (4,2,0,struct.pack('<I',1)+pl+struct.pack('<III',1,1,0)),
                      (3,2,NONE,struct.pack('<II',4,1)+pl+struct.pack('<I',19)),
                      (1,3,NONE,struct.pack('<IBB',4,1,0)),(2,3,1,second),
                      (5,1,1,struct.pack('<Bi6dIII',0,3,1,2,3,4,5,6,2,0,1)),
                      (5,2,1,struct.pack('<6dBiB',2,3,4,5,6,7,0,5,1)),
                      (4,1,1,struct.pack('<IQ',0,tf.xxhash64(b''))),
                      (4,2,1,struct.pack('<III',0,1,1))]
            self.assertEqual(values,expected)
            # Every individual field omission must invalidate the corresponding payload.
            for stage,kind,frame,payload in values:
                with self.subTest(stage=stage,kind=kind,frame=frame):
                    with self.assertRaises(ValueError):
                        tf.decode_payload(stage,kind,payload[:-1],1 if frame==0 else 0)
                    with self.assertRaises(ValueError):
                        tf.decode_payload(stage,kind,payload[:-4],1 if frame==0 else 0)

        def test_initialization_fixtures(self):
            f=io.BytesIO((directory/'initialization.raw').read_bytes());actual=[]
            while f.tell()<len(f.getvalue()):actual.append(tf.exact(f,struct.unpack('<I',tf.exact(f,4))[0]))
            self.assertEqual(actual,initialization_payloads())
            summary=struct.pack('<iiiIIiiiII',3,0,0,1,4,2,0,0,1,3)
            self.assertEqual((directory/'map-summary.raw').read_bytes(),summary)
            rebuilt,_=sources.reconstruct_map([(0.1,0,0),(1.1,0,0),(0.2,0,0),(2.1,0,0),(3.1,0,0)],1.0,3)
            self.assertEqual(rebuilt,summary)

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
            divergence=(d/'valid-divergence.bin').read_bytes()
            f=io.BytesIO(divergence);tf.read_header(f);start=f.tell()
            # 手順4の引き継ぎ(trace-b.md)で C++ 固定ファイルの S3b を grp=NONE にし、
            # grp だけ正した写しをやめた。grp≠NONE の負例は
            # test_divergence_s3b_identifiers_and_order にある。
            self.assertEqual(struct.unpack('<BBIIII',f.read(18)),(6,2,1,3,NONE,2))
            _,count,reason=self.check(divergence);self.assertEqual((count,reason),(1,0))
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
            # valid-divergence.bin は手順4の引き継ぎで正例になった(test_cpp_fixture を参照)。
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
                    elif isinstance(reason,str):
                        with self.assertRaisesRegex(ValueError,reason):self.check(data)
                    else:
                        _,_,actual=self.check(data)
                        self.assertEqual(actual,reason)
    return FixtureTests

def suite(fixtures=None):
    classes=[HashTests,FormatTests,InputCutTests,WrapperTests,StageTests,ReviewFormatTests,SourceTests,InitializationTests,GroupTests,S7Tests,S8S9Tests]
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
