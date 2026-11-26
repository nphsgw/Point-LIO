"""Specification-derived S7 wires, independent of the decoder and C++ writer."""
import io
import struct
import unittest
from unittest.mock import patch
import trace_format as tf


def point_wire(level, base=10):
    n=5 if level else 1
    wire=struct.pack('<3fB',base+.25,base+1.5,base+2.75,n)
    wire+=struct.pack('<'+'I'*n,*range(base+3,base+3+n))
    wire+=struct.pack('<'+'d'*n,*(base/4096+i+.125 for i in range(n)))
    wire+=struct.pack('<B',bool(level))
    if level:wire+=struct.pack('<d',base/4096+5.25)
    wire+=struct.pack('<BdB',1,base+31.5,bool(level))
    if level:
        wire+=struct.pack('<B5f',level>=2,base+40.25,base+41.5,base+42.75,base+43.125,base+44.375)
        if level>=2:wire+=struct.pack('<f',base+45.625)
    return wire+bytes([level==3])


def pair(seq=0,idx=-1,k=0,levels=(0,),selected=True,first=True):
    state=[1000+i+.125 for i in range(42)]
    cov=[[2000+30*r+c+.25 for c in range(30)] for r in range(30)]
    sw=struct.pack('<42d',*state);cw=struct.pack('<900d',*(x for row in cov for x in row))
    sh=tf.xxhash64(sw);ch=tf.xxhash64(cw)
    pin=struct.pack('<IQQB',seq,sh,ch,selected)+(cw if selected else b'')
    pin+=struct.pack('<iiIQB',idx,k,len(levels),0x1122334455667788,first)
    if first:pin+=struct.pack('<Q',0x8877665544332211)
    effective=levels.count(3);valid=effective>0;branch=(effective>=30) if valid else 2
    pout=struct.pack('<BBBI',selected,valid,branch,effective)
    pout+=b''.join(point_wire(level,10+100*i) for i,level in enumerate(levels))
    pout+=b''.join(struct.pack('<4f',500+4*i+.25,501+4*i+.5,502+4*i+.75,503+4*i+.125) for i in range(len(levels)))
    pout+=sw+struct.pack('<QQBB',sh,ch,0,0)
    if selected:
        pout+=cw+struct.pack('<I',effective)+struct.pack('<'+'d'*effective,*(3000+i+.25 for i in range(effective)))
        pout+=struct.pack('<I',effective)+struct.pack('<'+'d'*(effective*12),*(4000+i+.5 for i in range(effective*12)))
    return pin,pout


class S7Tests(unittest.TestCase):
    def test_decode_all_fields_and_conditions(self):
        for selected in (False,True):
            for first in (False,True):
                levels=(0,1,2,3);pin,pout=pair(37,-7,41,levels,selected,first)
                sw=struct.pack('<42d',*(1000+i+.125 for i in range(42)))
                cov=[[2000+30*r+c+.25 for c in range(30)] for r in range(30)]
                cw=struct.pack('<900d',*(x for row in cov for x in row))
                inlet=dict(s7=37,state_hash=tf.xxhash64(sw),cov_hash=tf.xxhash64(cw),selected=selected,
                           idx=-7,k=41,n=4,points_hash=0x1122334455667788,first=first)
                if selected:inlet['cov']=cov
                if first:inlet['map_hash']=0x8877665544332211
                points=[]
                for i,level in enumerate(levels):
                    b=10+100*i;n=5 if level else 1
                    p=dict(query=[b+.25,b+1.5,b+2.75],near=list(range(b+3,b+3+n)),
                           distances=[b/4096+j+.125 for j in range(n)],has_next=bool(level),
                           has_outside=True,outside_distance=b+31.5,fitted=bool(level),accepted=level==3)
                    if level:p['next_distance']=b/4096+5.25
                    if level:p.update(plane=level>=2,pabcd=[b+40.25,b+41.5,b+42.75,b+43.125],residual=b+44.375)
                    if level>=2:p['pd2']=b+45.625
                    points.append(p)
                outlet=dict(selected=selected,valid=True,branch=0,effective=1,details=points,
                            points=[[500+4*i+.25,501+4*i+.5,502+4*i+.75,503+4*i+.125] for i in range(4)],
                            state=[1000+i+.125 for i in range(42)],state_hash=tf.xxhash64(sw),cov_hash=tf.xxhash64(cw),state_bad=False,cov_bad=False)
                if selected:outlet.update(cov=cov,z=[3000.25],hx=[[4000+i+.5 for i in range(12)]])
                self.assertEqual(tf.decode_payload(13,1,pin),inlet)
                self.assertEqual(tf.decode_payload(13,2,pout,4),outlet)
                for kind,p in ((1,pin),(2,pout)):
                    # Every byte deletion must fail, including all conditional fields.
                    for pos in range(len(p)):
                        with self.assertRaises(ValueError,msg=f'S7/{kind} missing byte {pos}'):
                            tf.decode_payload(13,kind,p[:pos]+p[pos+1:],4)
                    with self.assertRaisesRegex(ValueError,'surplus stage payload'):tf.decode_payload(13,kind,p+b'\0',4)
        with self.assertRaisesRegex(ValueError,'S7 OUT without IN'):tf.decode_payload(13,2,pout)
        with self.assertRaisesRegex(ValueError,'S7 kind'):tf.decode_payload(13,3,b'')

    def test_empty_conditionals_and_hashes(self):
        pin,pout=pair(levels=(0,))
        d=tf.decode_payload(13,2,pout,1);self.assertEqual((d['z'],d['hx']),([],[]))
        # No next/outside candidates, no plane: conditionals really absent.
        simple=struct.pack('<3fBBB',1,2,3,0,0,0)+bytes(2)
        tail=pair(levels=(0,),selected=False)[1]
        wire=tail[:7]+simple+tail[7+len(point_wire(0)):]
        d=tf.decode_payload(13,2,wire,1)
        self.assertEqual(d['details'],[dict(query=[1,2,3],near=[],distances=[],has_next=False,has_outside=False,fitted=False,accepted=False)])
        for kind,p in ((1,pin),(2,pout)):
            for offset,label in ([(12,'cov')] if kind==1 else [(len(p)-7216-10,'state'),(len(p)-7216-2,'cov')]):
                bad=bytearray(p);bad[offset]^=1
                with self.assertRaisesRegex(ValueError,label+' hash'):tf.decode_payload(13,kind,bad,1)

    def test_invalid_failure_matrices_and_nonfinite_flags(self):
        pin,pout=pair(levels=(0,))
        # A failed update must have empty matrices even with recorded covariance.
        for bad in (pout[:-8]+struct.pack('<IdI',1,9.25,0),
                    pout[:-4]+struct.pack('<I12d',1,*range(12))):
            with self.assertRaisesRegex(ValueError,'row count'):tf.decode_payload(13,2,bad,1)
        start=7+len(point_wire(0))+16
        for offset,label in ((start,'state'),(start+354,'cov')):
            bad=bytearray(pout);struct.pack_into('<d',bad,offset,float('inf'))
            hash_offset=start+336 if label=='state' else start+344
            length=336 if label=='state' else 7200
            struct.pack_into('<Q',bad,hash_offset,tf.xxhash64(bad[offset:offset+length]))
            with self.assertRaisesRegex(ValueError,'nonfinite'):tf.decode_payload(13,2,bad,1)
            bad[start+352+(label=='cov')]=1
            self.assertTrue(tf.decode_payload(13,2,bad,1)[label+'_bad'])

    def test_s5_inlet_covariance_hash(self):
        from test_trace_format import group_payloads
        p=next(p for s,k,p in group_payloads() if (s,k)==(10,1))
        tf.decode_payload(10,1,p)
        bad=bytearray(p);bad[8]^=1
        with self.assertRaisesRegex(ValueError,'cov hash'):tf.decode_payload(10,1,bad)

    def test_failure_priority_and_reversed_copy(self):
        cases=((0,0),(1,0),(2,0),(2,1))
        decoded=[tf.decode_payload(13,2,pair(levels=levels)[1],2) for levels in cases]
        self.assertEqual([tf.s7_failure(d['details']) for d in decoded],[1,2,3,3])
        # A reversed first-match classifier loses the furthest-progress rule.
        def reversed_failure(points):
            if any(not p['fitted'] for p in points):return 1
            if any(p['fitted'] and not p['plane'] for p in points):return 2
            return 3
        self.assertNotEqual([reversed_failure(d['details']) for d in decoded],[1,2,3,3])
        from test_trace_format import GroupTests, InitializationTests
        stages=GroupTests().stages()
        # The full-record group fixture must also remain valid.
        InitializationTests().check_stages(stages)

    def stream(self,levels,interval=64,override=None):
        from test_trace_format import GroupTests, ReviewFormatTests, group_payloads, record, header
        stages=GroupTests().stages();start=next(i for i,x in enumerate(stages) if x[:2]==(8,1))
        groups=[(level,) if isinstance(level,int) else tuple(level) for level in levels]
        n=len(groups);raw=tuple((len_sum+j+1,2,3,4,i+1) for i,group in enumerate(groups)
                               for len_sum in [sum(len(g) for g in groups[:i])] for j in range(len(group)))
        stages=stages[:start-2]+ReviewFormatTests().pair(3,times=tuple(map(len,groups)),assignment=tuple(range(len(raw))),points=raw)
        counts={};idx=-1
        for seq,group in enumerate(groups):
            # Independent §6 oracle, counts advance even if selected otherwise.
            effective=group.count(3)
            category=(3 if 2 in group else 2 if 1 in group else 1)
            key=('branch',int(effective>=30)) if effective else ('failure',category)
            rank=counts.get(key,0);counts[key]=rank+1
            selected=seq==0 or seq==n-1 or seq%interval==0 or rank<100
            if override and seq in override:selected=override[seq]
            for s,k,p in group_payloads():
                if s==13:continue
                if (s,k)==(8,1):p=struct.pack('<Bii',seq==0,idx,seq)+p[9:]
                stages.append((s,k,3,seq,p))
            pin,pout=pair(seq,idx,seq,group,selected,seq==0)
            stages.extend([(13,1,3,seq,pin),(13,2,3,seq,pout)]);idx+=len(group)
        from test_trace_format import frame_tail
        stages+=frame_tail(3,sum(map(len,groups)))
        h=header()[:-8]+struct.pack('<II',interval,100)
        return h+b''.join(record(s,k,i,f,g,p) for i,(s,k,f,g,p) in enumerate(stages))+record(call=len(stages),payload=struct.pack('<BI',0,len(stages)))

    def test_thinning_counts_and_no_thin(self):
        levels=[3]*135+[(3,)*30]*135+[0]*135+[1]*135+[(2,1)]*135
        wire=self.stream(levels);tf.check(io.BytesIO(wire))
        from test_trace_format import header
        offset=len(header())-8
        bad=bytearray(wire);struct.pack_into('<I',bad,offset,63)
        # This case tests header validation, not selection recomputation.
        with self.assertRaisesRegex(ValueError,'invalid thinning rule'):tf.check(io.BytesIO(bad))
        tf.check(io.BytesIO(self.stream(levels,1)))
        def reversed_failure(points):
            if any(not p['fitted'] for p in points):return 1
            if any(p['fitted'] and not p['plane'] for p in points):return 2
            return 3
        with patch.object(tf,'s7_failure',reversed_failure):
            with self.assertRaisesRegex(ValueError,'thinning'):tf.check(io.BytesIO(wire))
        # Replace both payloads with a complete, internally consistent selected
        # pair. Only the §6 rule can reject this extra selection at s7=101.
        bad=self.stream(levels,override={101:True})
        with self.assertRaisesRegex(ValueError,'thinning'):tf.check(io.BytesIO(bad))

    def test_selection_and_first_flags_with_matching_lengths(self):
        from test_trace_format import GroupTests,InitializationTests
        check=InitializationTests().check_stages
        stages=GroupTests().two_groups();check(stages)
        ins=[i for i,x in enumerate(stages) if x[:2]==(13,1)]
        self.assertEqual(len(ins),2)
        # No surplus bytes: OUT omits COV/Z/HX while its IN still selects them.
        i=ins[0];bad=list(stages)
        out=pair(0,-1,0,(0,0),False,True)[1]
        tf.decode_payload(13,2,out,2)
        bad[i+1]=(*bad[i+1][:4],out)
        with self.assertRaisesRegex(ValueError,'S7 IN/OUT covariance selection mismatch'):check(bad)
        for index,first,levels,idx,k in ((ins[0],False,(0,0),-1,0),(ins[1],True,(0,),1,1)):
            bad=list(stages);pin=pair(k,idx,k,levels,True,first)[0]
            self.assertEqual(tf.decode_payload(13,1,pin)['first'],first)
            bad[index]=(*bad[index][:4],pin)
            with self.subTest(group=k):
                with self.assertRaisesRegex(ValueError,'S7 first/map hash presence'):check(bad)

    def test_interval_63_selection_under_interval_64_header(self):
        from test_trace_format import header
        wire=bytearray(self.stream([3]*140,interval=63))
        struct.pack_into('<I',wire,len(header())-8,64)
        self.assertEqual(tf.read_header(io.BytesIO(wire))['interval'],64)
        with self.assertRaisesRegex(ValueError,'thinning'):tf.check(io.BytesIO(wire))

    def test_near_candidate_relationships(self):
        # Conditional field lengths match their flags; the decoder must reach
        # the targeted relation rather than rejecting missing/surplus bytes.
        cases=[('has_next',0,13+4+8,'B',1,'S7 next candidate requires five neighbors'),
               ('distances',1,13+5*4,'d',2.0,'S7 neighbor distances are not ascending'),
               ('next_distance',1,13+5*4+5*8+1,'d',1.0,'S7 next distance precedes neighbors'),
               ('outside_distance',1,13+5*4+5*8+1+8+1,'d',24.0,'S7 outside distance below range')]
        self.assertEqual(len(cases),4)
        for label,level,offset,fmt,value,message in cases:
            original=point_wire(level);changed=bytearray(original)
            if label=='has_next':
                # Add a next-candidate flag/distance to a one-neighbor point.
                changed=changed[:offset]+struct.pack('<Bd',1,5.25)+changed[offset+1:]
            else:struct.pack_into('<'+fmt,changed,offset,value)
            payload=pair(levels=(level,),selected=False)[1]
            payload=payload[:7]+changed+payload[7+len(original):]
            with self.subTest(case=label):
                with self.assertRaisesRegex(ValueError,message):tf.decode_payload(13,2,payload,1)

    def test_candidate_distances_within_search_range(self):
        cases=[('neighbor',0,13+4,'S7 neighbor distance outside range'),
               ('next',1,13+5*4+5*8+1,'S7 next candidate distance outside range')]
        self.assertEqual(len(cases),2)
        for label,level,offset,message in cases:
            # The one-neighbor case has no next candidate, so an out-of-range
            # neighbor cannot be rejected by the next/last relation instead.
            for distance in (25.0,26.0):
                payload=bytearray(pair(levels=(level,),selected=False)[1])
                struct.pack_into('<d',payload,7+offset,distance)
                with self.subTest(candidate=label,distance=distance):
                    with self.assertRaisesRegex(ValueError,message):tf.decode_payload(13,2,payload,1)

    def test_equal_distance_neighbors_follow_pid_order(self):
        payload=bytearray(pair(levels=(1,),selected=False)[1])
        near_start=7+13;distance_start=near_start+5*4
        distance=struct.unpack_from('<d',payload,distance_start)[0]
        struct.pack_into('<d',payload,distance_start+8,distance)
        result=tf.decode_payload(13,2,payload,1)
        self.assertEqual(result['details'][0]['distances'][:2],[distance,distance])
        self.assertEqual(result['details'][0]['near'][:2],[13,14])
        struct.pack_into('<II',payload,near_start,14,13)
        with self.assertRaisesRegex(ValueError,'S7 equal-distance pid order'):tf.decode_payload(13,2,payload,1)

    def test_order_identifiers_flags_and_relationships(self):
        from test_trace_format import GroupTests,InitializationTests
        stages=GroupTests().stages();check=InitializationTests().check_stages
        check(stages)
        i=next(i for i,x in enumerate(stages) if x[:2]==(13,1));o=i+1
        for position,offset,fmt,value,message in [
                (i,0,'I',1,'S7 counter not contiguous from zero'),
                (i,7221,'i',0,'S7 idx/k/n differs from S0/time_seq'),
                (i,7225,'i',1,'S7 idx/k/n differs from S0/time_seq'),
                (i,7229,'I',2,'S7 idx/k/n differs from S0/time_seq'),
                (o,1,'B',1,'S7 valid/effective mismatch'),
                (o,2,'B',0,'S7 branch/valid/effective mismatch'),
                (o,3,'I',1,'S7 effective/accepted mismatch')]:
            bad=list(stages);p=bytearray(bad[position][4]);struct.pack_into('<'+fmt,p,offset,value);bad[position]=(*bad[position][:4],bytes(p))
            with self.subTest(position=position,offset=offset):
                with self.assertRaisesRegex(ValueError,message):check(bad)
        with self.assertRaisesRegex(ValueError,'incomplete group stage order'):check(stages[:-4])
        bad=stages[:i-2]+stages[i:]+stages[i-2:i]
        with self.assertRaisesRegex(ValueError,'S7 must immediately follow S4g'):check(bad)
        for time in (4.0,5.0):
            bad=list(stages);j=next(j for j,x in enumerate(bad) if x[:2]==(9,1));p=bytearray(bad[j][4]);struct.pack_into('<d',p,28,time);bad[j]=(*bad[j][:4],bytes(p))
            with self.assertRaisesRegex(ValueError,'S4i.*time'):check(bad)
        # Frame stages after complete groups must not report S5 presence.
        from s8_s9_cases import S9
        stages=stages[:-2]
        check(stages+[(14,3,3,0xffffffff,S9),(15,1,3,0xffffffff,b'\0')])
        for stage,kind,payload in ((14,3,S9),(15,1,b'\0')):
            with self.assertRaisesRegex(ValueError,'frame stage before group completed'):
                check(stages[:-2]+[(stage,kind,3,0xffffffff,payload)])
