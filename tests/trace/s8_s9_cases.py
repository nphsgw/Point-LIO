"""S9/S8 contracts from trace-format v6, using independent wire values."""
import io
import struct
import unittest
import tempfile
from pathlib import Path
import trace_format as tf


S9 = struct.pack('<QdII7dB', 17, 12.25, 12, 250000000,
                 1, 2, 3, .25, .5, .75, 1, 2)
S8_IN = struct.pack('<BIQQ', 1, 5, 19, 23)
S8_OUT = struct.pack('<4IIIiiiIQ', 3, 0, 2, 4, 31, 1, -1, 2, -3, 7, 29)


class S8S9Tests(unittest.TestCase):
    def test_source_checker_rejects_broken_output_and_wiring(self):
        from test_trace_format import header,record
        from s7_cases import pair
        import check_s8_s9
        pin,pout=pair()
        s9=struct.pack('<Q',tf.decode_payload(13,2,pout,1)['state_hash'])+S9[8:]
        def wire(output=s9,tail=True):
            rows=[(13,1,pin),(13,2,pout),(14,3,output)]
            if tail:rows.append((15,1,b'\0'))
            return header()+b''.join(record(s,k,i,3,0,p) for i,(s,k,p) in enumerate(rows))+record(call=len(rows))
        with tempfile.TemporaryDirectory() as directory:
            trace=Path(directory)/'trace';odom=Path(directory)/'odom'
            odom.write_bytes(s9[16:80]+bytes(36*8));trace.write_bytes(wire())
            self.assertEqual(check_s8_s9.check(trace,odom),(1,0,1,0))
            for offset,message in ((0,'state hash'),(16,'rounded timestamp'),(24,'odom.bin')):
                bad=bytearray(s9);bad[offset]^=1;trace.write_bytes(wire(bad))
                with self.assertRaisesRegex(ValueError,message):check_s8_s9.check(trace,odom)
            trace.write_bytes(wire(tail=False))
            with self.assertRaisesRegex(ValueError,'frame counts'):check_s8_s9.check(trace,odom)
            trace.write_bytes(wire());odom.write_bytes(odom.read_bytes()*2)
            with self.assertRaisesRegex(ValueError,'missing from S9'):check_s8_s9.check(trace,odom)

    def test_s8_source_hashes_and_pid(self):
        from test_trace_format import header,record
        from s7_cases import pair
        import check_s8_s9
        pin,pout=pair(levels=(0,)*5)
        s9=struct.pack('<Q',tf.decode_payload(13,2,pout,5)['state_hash'])+S9[8:]
        world=b''.join(struct.pack('<4f',500+4*i+.25,501+4*i+.5,502+4*i+.75,503+4*i+.125) for i in range(5))
        near=b''.join(struct.pack('<BI',1,13+100*i) for i in range(5))
        inlet=struct.pack('<BIQQ',1,5,tf.xxhash64(world),tf.xxhash64(near))
        outlet=struct.pack('<4IIIQ',3,0,2,4,0,0,29)
        def wire(inlet=inlet,outlet=outlet):
            rows=[(13,1,pin),(13,2,pout),(14,3,s9),(15,1,inlet),(15,2,outlet)]
            return header()+b''.join(record(s,k,i,3,0,p) for i,(s,k,p) in enumerate(rows))+record(call=len(rows))
        with tempfile.TemporaryDirectory() as directory:
            trace=Path(directory)/'trace';odom=Path(directory)/'odom'
            odom.write_bytes(s9[16:80]+bytes(36*8));trace.write_bytes(wire())
            self.assertEqual(check_s8_s9.check(trace,odom),(1,1,0,0))
            for offset,message in ((1,'point count'),(5,'world hash'),(13,'near hash')):
                bad=bytearray(inlet);bad[offset]^=1;trace.write_bytes(wire(inlet=bad))
                with self.assertRaisesRegex(ValueError,message):check_s8_s9.check(trace,odom)
            bad=bytearray(outlet);bad[16]=1;trace.write_bytes(wire(outlet=bad))
            with self.assertRaisesRegex(ValueError,'first pid'):check_s8_s9.check(trace,odom)

    def test_s8_world_hash_preserves_signaling_nan_bits(self):
        from test_trace_format import header, record
        from s7_cases import pair
        import check_s8_s9

        pin, pout = pair(levels=(0,)*5)
        s9 = struct.pack('<Q', tf.decode_payload(13, 2, pout, 5)['state_hash']) + S9[8:]
        world = b''.join(struct.pack('<4f', 500+4*i+.25, 501+4*i+.5,
                                    502+4*i+.75, 503+4*i+.125) for i in range(5))
        self.assertEqual(pout.count(world), 1)
        signaling = world[:12] + struct.pack('<I', 0x7f800001) + world[16:]
        quiet = world[:12] + struct.pack('<I', 0x7fc00001) + world[16:]
        pout = pout.replace(world, signaling)
        near = b''.join(struct.pack('<BI', 1, 13+100*i) for i in range(5))
        outlet = struct.pack('<IIIQ', 0, 0, 0, 29)

        with tempfile.TemporaryDirectory() as directory:
            trace = Path(directory)/'trace'
            odom = Path(directory)/'odom'
            odom.write_bytes(s9[16:80] + bytes(36*8))
            for expected_world in (signaling, quiet):
                matches = expected_world == signaling
                with self.subTest(matches=matches):
                    inlet = struct.pack('<BIQQ', 1, 5, tf.xxhash64(expected_world), tf.xxhash64(near))
                    rows = [(13, 1, 0, pin), (13, 2, 0, pout), (14, 3, tf.NONE, s9),
                            (15, 1, tf.NONE, inlet), (15, 2, tf.NONE, outlet)]
                    trace.write_bytes(header() + b''.join(
                        record(stage, kind, call, 3, group, payload)
                        for call, (stage, kind, group, payload) in enumerate(rows)
                    ) + record(call=len(rows), payload=struct.pack('<BI', 0, len(rows))))
                    if matches:
                        self.assertEqual(check_s8_s9.check(trace, odom), (1, 1, 0, 0))
                    else:
                        with self.assertRaisesRegex(ValueError, 'S8 world hash differs from S7'):
                            check_s8_s9.check(trace, odom)

    def test_wire_fields(self):
        self.assertEqual(tf.decode_payload(14, 3, S9), dict(
            state_hash=17, time=12.25, sec=12, nsec=250000000,
            pos=[1, 2, 3], q=[.25, .5, .75, 1], branch=2))
        self.assertEqual(tf.decode_payload(15, 1, S8_IN),
                         dict(called=True, n=5, points_hash=19, near_hash=23))
        self.assertEqual(tf.decode_payload(15, 1, b'\0'), dict(called=False))
        self.assertEqual(tf.decode_payload(15, 2, S8_OUT, 5), dict(
            indices=[0, 2, 4], first_pid=31, evicted=[([-1, 2, -3], 7)], hash=29))
        empty=struct.pack('<IIIQ',0,31,0,29)
        self.assertEqual(tf.decode_payload(15,2,empty,5)['indices'],[])

    def test_missing_surplus_kind_and_ranges(self):
        for stage,kind,wire,n in ((14,3,S9,None),(15,1,S8_IN,None),(15,2,S8_OUT,5)):
            for i in range(len(wire)):
                with self.assertRaises(ValueError):tf.decode_payload(stage,kind,wire[:i]+wire[i+1:],n)
            with self.assertRaisesRegex(ValueError,'surplus'):tf.decode_payload(stage,kind,wire+b'\0',n)
        for offset,fmt,value,message in ((20,'I',10**9,'nsec'),(80,'B',4,'branch')):
            wire=bytearray(S9);struct.pack_into('<'+fmt,wire,offset,value)
            with self.assertRaisesRegex(ValueError,message):tf.decode_payload(14,3,wire)
        for stage,kind,wire in ((14,1,S9),(15,3,b'\0')):
            with self.assertRaisesRegex(ValueError,'kind|EV'):tf.decode_payload(stage,kind,wire)
        for indices in ((0,5),(2,2),(3,1)):
            wire=struct.pack('<I',len(indices))+struct.pack('<2I',*indices)+struct.pack('<IIQ',0,0,1)
            with self.assertRaisesRegex(ValueError,'indices'):tf.decode_payload(15,2,wire,5)
        with self.assertRaisesRegex(ValueError,'without IN'):tf.decode_payload(15,2,S8_OUT)
        with self.assertRaisesRegex(ValueError,'count'):tf.decode_payload(15,1,struct.pack('<BIQQ',1,4,0,0))
        wire=bytearray(S8_OUT);struct.pack_into('<I',wire,16,tf.NONE-1)
        with self.assertRaisesRegex(ValueError,'pid'):tf.decode_payload(15,2,wire,5)

    def test_frame_tail_order_and_group_count(self):
        from test_trace_format import GroupTests, InitializationTests
        check=InitializationTests().check_stages
        base=GroupTests().two_groups()[:-2]
        tail=[(14,3,3,tf.NONE,S9),(15,1,3,tf.NONE,b'\0')]
        check(base+tail)
        for bad in (base,base+tail[:1]):
            with self.assertRaisesRegex(ValueError,'frame missing S9 / S8'):check(bad)
        for stage in tail:
            with self.assertRaisesRegex(ValueError,'group count'):
                check(base[:-12]+[stage])
        for bad,message in ((tail+tail[:1],'S9 order'),
                            (tail[1:], 'S8 before S9'),
                            (tail[:1]+tail[:1], 'S9 order'),
                            (tail+[(15,2,3,tf.NONE,struct.pack('<IIIQ',0,0,0,0))], 'OUT without IN')):
            with self.assertRaisesRegex(ValueError,message):check(base+bad)
        with self.assertRaisesRegex(ValueError,'frame'):
            check(base+[(14,3,4,tf.NONE,S9)])
        with self.assertRaisesRegex(ValueError,'after frame tail'):
            check(base+tail+base[-12:])

    def _frame_with_points(self, count):
        from test_trace_format import GroupTests, ReviewFormatTests, synthetic_groups

        frame = 3
        stages = GroupTests().stages()
        voxel_start = next(i for i, row in enumerate(stages) if row[:3] == (4, 1, frame))
        points = tuple((i, 2, 3, 4, 5) for i in range(count))
        voxel = ReviewFormatTests().pair(frame, times=(count,),
                                        assignment=tuple(range(count)), points=points)
        return stages[:voxel_start] + voxel + synthetic_groups(frame, [count], True)

    def test_s8_called_at_four_points(self):
        from test_trace_format import InitializationTests, frame_tail

        stages = self._frame_with_points(4)
        # A called IN must declare at least five points to pass payload decoding.
        stages[-1:] = frame_tail(3, 5)[1:]
        with self.assertRaisesRegex(ValueError, '^S8 count / called differs from frame points$'):
            InitializationTests().check_stages(stages)

    def test_s8_not_called_at_five_points(self):
        from test_trace_format import InitializationTests, frame_tail

        stages = self._frame_with_points(5)
        stages[-2:] = frame_tail(3, 4)[1:]
        with self.assertRaisesRegex(ValueError, '^S8 count / called differs from frame points$'):
            InitializationTests().check_stages(stages)

    def test_s8_called_with_wrong_point_count(self):
        from test_trace_format import InitializationTests, frame_tail

        stages = self._frame_with_points(5)
        stages[-2] = frame_tail(3, 6)[1]
        with self.assertRaisesRegex(ValueError, '^S8 count / called differs from frame points$'):
            InitializationTests().check_stages(stages)

    def _check_bad_tail_identifier(self, index, frame, group, message):
        from test_trace_format import GroupTests, InitializationTests

        stages = GroupTests().stages()
        stage, kind, _, _, payload = stages[index]
        stages[index] = (stage, kind, frame, group, payload)
        with self.assertRaisesRegex(ValueError, message):
            InitializationTests().check_stages(stages)

    def test_s9_with_group_identifier(self):
        self._check_bad_tail_identifier(-2, 3, 0, '^frame stage has group identifier$')

    def test_s8_in_with_group_identifier(self):
        self._check_bad_tail_identifier(-1, 3, 0, '^frame stage has group identifier$')

    def test_s9_without_frame_identifier(self):
        self._check_bad_tail_identifier(-2, tf.NONE, tf.NONE, '^frame tail identifier$')

    def test_s8_in_without_frame_identifier(self):
        self._check_bad_tail_identifier(-1, tf.NONE, tf.NONE, '^frame tail identifier$')

    def test_duplicate_s8_in(self):
        from test_trace_format import GroupTests, InitializationTests

        stages = GroupTests().stages()
        # called=0 leaves no pending OUT to mask the duplicate-IN check.
        stages.append(stages[-1])
        with self.assertRaisesRegex(ValueError, '^S8 order / duplicate$'):
            InitializationTests().check_stages(stages)

    def test_source_checker_s8_not_called_at_five_points(self):
        from test_trace_format import StageTests, frame_tail
        import check_s8_s9

        stages = self._frame_with_points(5)
        s7_out = stages[-4][4]
        state_hash = tf.decode_payload(13, 2, s7_out, 5)['state_hash']
        s9 = struct.pack('<Q', state_hash) + S9[8:]
        stages[-3:] = [(14, 3, 3, tf.NONE, s9), frame_tail(3, 4)[1]]
        with tempfile.TemporaryDirectory() as directory:
            trace = Path(directory) / 'trace'
            odom = Path(directory) / 'odom'
            trace.write_bytes(StageTests().wire(stages))
            odom.write_bytes(s9[16:80] + bytes(36*8))
            with self.assertRaisesRegex(ValueError, '^S8 called threshold$'):
                check_s8_s9.check(trace, odom)
