"""Unit tests for J2 wiring injection preparation, target selection, and verification."""
import io
import json
from pathlib import Path
import shutil
import struct
import subprocess
import tempfile
import unittest

import compare_trace as compare
from test_compare_trace import CONFIG, NONE, processing_frame, replace_field, wire
import trace_format as tf

REPO = Path(__file__).resolve().parents[2]


def two_processing_frames_trace():
    """Build a valid full trace containing two processed frames with distinct outputs."""
    stages = processing_frame()

    # Make S4g change state_hash, S6 change cov_hash, S7 change state_hash,
    # and add a second IMU update + second processed frame with distinct points.
    def make_state(pos_x):
        return struct.pack(
            '<42d',
            *([pos_x, 0, 0] + [1, 0, 0, 0, 1, 0, 0, 0, 1] * 2
              + [0] * 14 + [-9.81] + [0] * 6),
        )

    def make_cov(diag0):
        return struct.pack(
            '<900d',
            *(0.0 if r != c else (diag0 if r == 0 else (0.01 if r < 21 else 0.0001 if r < 24 else 0.001))
              for r in range(30) for c in range(30)),
        )

    s0_state = make_state(0.0)
    s0_sh = tf.xxhash64(s0_state)
    c0 = make_cov(0.01)
    c0_ch = tf.xxhash64(c0)

    c1 = make_cov(0.02)
    c1_ch = tf.xxhash64(c1)

    s1_state = make_state(1.0)
    s1_sh = tf.xxhash64(s1_state)

    s2_state = make_state(2.0)
    s2_sh = tf.xxhash64(s2_state)

    map_hash = 0x8877665544332211

    # Frame 1: S6 OUT changes cov c0 -> c1, S4g OUT changes state s0 -> s1, S7 OUT changes state s1 -> s2.
    s6_out_idx = next(i for i, s in enumerate(stages) if s[:2] == (11, 2))
    s4g_in_idx = next(i for i, s in enumerate(stages) if s[:2] == (12, 1))
    s4g_out_idx = next(i for i, s in enumerate(stages) if s[:2] == (12, 2))
    s7_in_idx = next(i for i, s in enumerate(stages) if s[:2] == (13, 1))
    s7_out_idx = next(i for i, s in enumerate(stages) if s[:2] == (13, 2))
    s9_idx = next(i for i, s in enumerate(stages) if s[:2] == (14, 3))

    stages[s6_out_idx] = (11, 2, 1, 0, bytes(54) + s0_state + struct.pack('<QQ', s0_sh, c1_ch) + c1 + bytes(2))
    stages[s4g_in_idx] = (12, 1, 1, 0, struct.pack('<QQ2d4I', s0_sh, c1_ch, 4, 5, 0, 2, 2, 1))
    stages[s4g_out_idx] = (12, 2, 1, 0, struct.pack('<2d', 1, 5) + s1_state + struct.pack('<QQ', s1_sh, c1_ch) + bytes(2))

    points1 = b''.join(struct.pack('<5f', i, 2, 3, 4, 5) for i in range(5))
    world1 = b''.join(struct.pack('<4f', i, 20, 30, 4) for i in range(5))
    near1 = struct.pack('<BI', 1, 0)
    details1 = struct.pack('<3f', 1, 2, 3) + near1 + struct.pack('<d', 0.25) + bytes(4)

    stages[s7_in_idx] = (
        13, 1, 1, 0,
        struct.pack('<IQQB', 0, s1_sh, c1_ch, 1) + c1
        + struct.pack('<iiIQBQ', -1, 0, 5, tf.xxhash64(points1), 1, map_hash),
    )
    stages[s7_out_idx] = (
        13, 2, 1, 0,
        struct.pack('<BBBI', 1, 0, 2, 0) + details1 * 5 + world1
        + s2_state + struct.pack('<QQ', s2_sh, c1_ch) + bytes(2) + c1 + bytes(8),
    )
    stages[s9_idx] = (14, 3, 1, NONE, struct.pack('<QdII7dB', s2_sh, 5, 5, 0, 2, 0, 0, 0, 0, 0, 1, 0))

    # Frame 2: new IMU (rec=4) with different values, new LiDAR (rec=5) with 5 distinct points.
    imu2 = struct.pack('<6d', 21, 22, 23, 24, 25, 26)
    points2 = b''.join(struct.pack('<5f', i + 10, 2, 3, 4, 5) for i in range(5))
    indices2 = struct.pack('<5I', *range(5))
    imu_queue2 = struct.pack('<4I', 2, 4, 4, 1)
    world2 = b''.join(struct.pack('<4f', i + 10, 20, 30, 4) for i in range(5))

    stages.extend([
        (1, 3, NONE, NONE, struct.pack('<IBBII', 4, 0, 0, 6, 0) + imu2),
        (3, 2, NONE, NONE, struct.pack('<II', 5, 5) + points2 + indices2),
        (1, 3, NONE, NONE, struct.pack('<IBB', 5, 1, 0)),
        (2, 3, 2, NONE, struct.pack('<IIddBBI', 5, 5, 6.995, 7, 0, 0, 0) + imu_queue2),
        (4, 1, 2, NONE, struct.pack('<IQ', 5, tf.xxhash64(points2))),
        (4, 2, 2, NONE, struct.pack('<I', 5) + points2 + struct.pack('<II', 1, 5) + indices2),
        (8, 1, 2, 0, struct.pack('<Bii3d', 0, -1, 0, 7, 5, 4) + imu_queue2),
        (8, 2, 2, 0, imu_queue2 + struct.pack('<2d', 5, 4)),
        (9, 1, 2, 0, struct.pack('<QQdId', s2_sh, c1_ch, 5, 4, 6)),
        (9, 2, 2, 0, struct.pack('<2d', 1, 6) + s2_state + struct.pack('<QQ', s2_sh, c1_ch) + bytes(2)),
        (10, 1, 2, 0, struct.pack('<QQ', s2_sh, c1_ch) + c1 + struct.pack('<Idd', 4, 6, 4)),
        (10, 2, 2, 0, struct.pack('<2d', 2, 6) + s2_state + struct.pack('<QQ', s2_sh, c1_ch) + c1 + bytes(2)),
        (11, 1, 2, 0, struct.pack('<QQ', s2_sh, c1_ch) + imu2),
        (11, 2, 2, 0, bytes(54) + s2_state + struct.pack('<QQ', s2_sh, c1_ch) + c1 + bytes(2)),
        (12, 1, 2, 0, struct.pack('<QQ2d', s2_sh, c1_ch, 6, 7) + imu_queue2),
        (12, 2, 2, 0, struct.pack('<2d', 1, 7) + s2_state + struct.pack('<QQ', s2_sh, c1_ch) + bytes(2)),
        (13, 1, 2, 0,
         struct.pack('<IQQB', 1, s2_sh, c1_ch, 1) + c1
         + struct.pack('<iiIQBQ', -1, 0, 5, tf.xxhash64(points2), 1, map_hash)),
        (13, 2, 2, 0,
         struct.pack('<BBBI', 1, 0, 2, 0) + details1 * 5 + world2
         + s2_state + struct.pack('<QQ', s2_sh, c1_ch) + bytes(2) + c1 + bytes(8)),
        (14, 3, 2, NONE, struct.pack('<QdII7dB', s2_sh, 7, 7, 0, 2, 0, 0, 0, 0, 0, 1, 0)),
        (15, 1, 2, NONE, struct.pack('<BIQQ', 1, 5, tf.xxhash64(world2), tf.xxhash64(near1 * 5))),
        (15, 2, 2, NONE, struct.pack('<IIIQ', 0, 1, 0, map_hash)),
    ])
    return stages


class J2InjectionTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.config = self.root / 'config.yaml'
        self.config.write_bytes(CONFIG)
        self.stages = two_processing_frames_trace()
        self.reference = self.root / 'reference.bin'
        self.reference.write_bytes(wire(self.stages))
        # Sanity check that our synthetic two-frame fixture is valid for both format and J2.
        compare.check_j2(io.BytesIO(self.reference.read_bytes()), self.config)

    def test_prepare_injects_into_disposable_copy_and_rejects_broken_anchor(self):
        import prepare_j2_injections as prep

        copy_root = self.root / 'src_copy'
        (copy_root / 'src').mkdir(parents=True)
        shutil.copy2(REPO / 'src/laserMapping.cpp', copy_root / 'src/laserMapping.cpp')
        prep.prepare(copy_root)
        patched = (copy_root / 'src/laserMapping.cpp').read_text()
        for name in ('s2b-points', 's6-imu', 's4g-cov', 's7-state', 's9-state'):
            self.assertIn(name, patched)
        # Running twice on already-patched source must fail anchor check.
        with self.assertRaises(ValueError):
            prep.prepare(copy_root)

    def test_select_and_verify_all_five_wiring_injections(self):
        import check_j2_injections as check

        targets = check.select_targets(self.reference)
        self.assertEqual(set(targets.keys()), set(check.INJECTIONS))

        # Apply each wiring mutation to the synthetic reference and verify check_injection passes,
        # while the unmodified reference (control) fails.
        for mode in check.INJECTIONS:
            target = targets[mode]
            mutated = list(self.stages)
            call = target['call']
            stage, kind, frame, group, payload = mutated[call]
            if mode == 's2b-points':
                prev_n = target['previous']['n']
                prev_hash = int(target['previous']['hash'], 16)
                mutated[call] = (stage, kind, frame, group, struct.pack('<IQ', prev_n, prev_hash))
            elif mode == 's6-imu':
                prev_bytes = bytes.fromhex(target['previous']['imu_hex'])
                mutated[call] = (stage, kind, frame, group, payload[:16] + prev_bytes)
            elif mode == 's4g-cov':
                prev_cov = int(target['previous']['cov_hash'], 16)
                replace_field(mutated, call, 8, 'Q', prev_cov)
            elif mode == 's7-state':
                prev_state = int(target['previous']['state_hash'], 16)
                replace_field(mutated, call, 4, 'Q', prev_state)
            elif mode == 's9-state':
                prev_state = int(target['previous']['state_hash'], 16)
                replace_field(mutated, call, 0, 'Q', prev_state)

            candidate = self.root / f'{mode}.bin'
            candidate.write_bytes(wire(mutated))

            with self.subTest(mode=mode):
                # Format check must pass on the injected trace.
                with candidate.open('rb') as stream:
                    tf.check(stream)
                # Verification must pass on the injected trace.
                result = check.verify_injection(self.reference, candidate, self.config, mode, target)
                self.assertEqual(result['call'], call)
                self.assertEqual(result['stage'], target['stage'])
                # Verification must fail on the uninjected control trace.
                with self.assertRaises(ValueError):
                    check.verify_injection(self.reference, self.reference, self.config, mode, target)
                # Verification must fail if the expected call is shifted.
                wrong_target = dict(target, call=call + 1)
                with self.assertRaises(ValueError):
                    check.verify_injection(self.reference, candidate, self.config, mode, wrong_target)

    def test_verify_rejects_arbitrary_wrong_value_and_trailing_truncation(self):
        import check_j2_injections as check

        targets = check.select_targets(self.reference)
        target = targets['s7-state']
        call = target['call']

        # Arbitrary wrong hash (not the previous output's state_hash) must be rejected.
        arbitrary = list(self.stages)
        replace_field(arbitrary, call, 4, 'Q', 0xdeadbeefcafebabe)
        arbitrary_path = self.root / 'arbitrary.bin'
        arbitrary_path.write_bytes(wire(arbitrary))
        with self.assertRaisesRegex(ValueError, r'expected previous'):
            check.verify_injection(self.reference, arbitrary_path, self.config, 's7-state', target)

        # Correct previous value, but truncated before terminal record must fail format check.
        mutated = list(self.stages)
        replace_field(mutated, call, 4, 'Q', int(target['previous']['state_hash'], 16))
        truncated_path = self.root / 'truncated.bin'
        full_bytes = wire(mutated)
        truncated_path.write_bytes(full_bytes[:-23])  # drop terminal record
        with self.assertRaises(ValueError):
            check.verify_injection(self.reference, truncated_path, self.config, 's7-state', target)

        # Mismatched input_sha256 in header must be rejected before J2 comparison.
        bad_header = bytearray(full_bytes)
        bad_header[len(wire([])) - 23 - 40] ^= 1
        bad_header_path = self.root / 'bad_header.bin'
        bad_header_path.write_bytes(bytes(bad_header))
        with self.assertRaisesRegex(ValueError, r'trace header input_sha256 differs'):
            check.verify_injection(self.reference, bad_header_path, self.config, 's7-state', target)

    def test_select_targets_edge_cases(self):
        import check_j2_injections as check

        # Single processed frame lacks a second S2b and second S6.
        single = self.root / 'single.bin'
        single.write_bytes(wire(processing_frame()))
        with self.assertRaisesRegex(ValueError, r'lacks targets for'):
            check.select_targets(single)

        # An S4i after S6 in the same group (dt_cov <= 0) must reset s6_cov_changed so S4g is not picked.
        stages = two_processing_frames_trace()
        s4g_in_idx = next(i for i, s in enumerate(stages) if s[:2] == (12, 1))
        s6_out = stages[s4g_in_idx - 1]
        s0_state = s6_out[4][54:54 + 336]
        s0_sh, c1_ch = struct.unpack_from('<QQ', s6_out[4], 54 + 336)
        extra_s4i = [
            (9, 1, 1, 0, struct.pack('<QQdId', s0_sh, c1_ch, 4, 2, 4)),
            (9, 2, 1, 0, struct.pack('<2d', 0, 4) + s0_state + struct.pack('<QQ', s0_sh, c1_ch) + bytes(2)),
        ]
        stages[s4g_in_idx:s4g_in_idx] = extra_s4i
        trace_path = self.root / 'reset_s4g_cov.bin'
        trace_path.write_bytes(wire(stages))
        with self.assertRaisesRegex(ValueError, r'lacks targets for: s4g-cov'):
            check.select_targets(trace_path)

    def test_s9_odom_verification(self):
        import check_j2_injections as check

        odom_struct = struct.Struct('<II7d36d')
        self.assertEqual(odom_struct.size, 352)
        zeros_cov = (0.0,) * 36

        # Test both s9_index=0 and s9_index=1 (verifies 352-byte stride, not 64-byte).
        targets = check.select_targets(self.reference)
        target0 = targets['s9-state']
        self.assertEqual(target0['s9_index'], 0)

        rec0_ref = odom_struct.pack(5, 0, 2.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, *zeros_cov)
        rec0_inj = odom_struct.pack(5, 0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, *zeros_cov)
        rec1_ref = odom_struct.pack(7, 0, 2.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, *zeros_cov)
        rec1_inj = odom_struct.pack(7, 0, 1.5, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, *zeros_cov)

        ref_odom = self.root / 'ref.odom.bin'
        inj_odom = self.root / 'inj.odom.bin'
        ref_odom.write_bytes(rec0_ref + rec1_ref)
        inj_odom.write_bytes(rec0_inj + rec1_ref)

        mutated = list(self.stages)
        call0 = target0['call']
        replace_field(mutated, call0, 0, 'Q', int(target0['previous']['state_hash'], 16))
        replace_field(mutated, call0, 24, 'd', 1.0)
        candidate = self.root / 's9_odom.bin'
        candidate.write_bytes(wire(mutated))

        check.verify_s9_odom(ref_odom, inj_odom, candidate, target0)

        # s9_index=1 positive case
        s9_calls = [i for i, s in enumerate(self.stages) if s[:2] == (14, 3)]
        target1 = dict(target0, call=s9_calls[1], s9_index=1)
        mutated1 = list(self.stages)
        replace_field(mutated1, s9_calls[1], 24, 'd', 1.5)
        candidate1 = self.root / 's9_odom_idx1.bin'
        candidate1.write_bytes(wire(mutated1))
        inj_odom1 = self.root / 'inj1.odom.bin'
        inj_odom1.write_bytes(rec0_ref + rec1_inj)
        check.verify_s9_odom(ref_odom, inj_odom1, candidate1, target1)

        # Negative: pose unchanged
        with self.assertRaisesRegex(ValueError, r'pose did not change'):
            check.verify_s9_odom(ref_odom, ref_odom, candidate, target0)
        # Negative: pose changed but disagrees with S9 EV payload
        wrong_pose_odom = self.root / 'wrong_pose.odom.bin'
        wrong_pose_odom.write_bytes(odom_struct.pack(5, 0, 9.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, *zeros_cov) + rec1_ref)
        with self.assertRaisesRegex(ValueError, r'pose differs from injected S9 EV'):
            check.verify_s9_odom(ref_odom, wrong_pose_odom, candidate, target0)
        # Negative: truncated / non-multiple record size
        short_odom = self.root / 'short.odom.bin'
        short_odom.write_bytes(rec0_inj[:64])
        with self.assertRaisesRegex(ValueError, r'not a multiple of 352'):
            check.verify_s9_odom(ref_odom, short_odom, candidate, target0)
        # Negative: fewer records than s9_index + 1
        one_rec_odom = self.root / 'one_rec.odom.bin'
        one_rec_odom.write_bytes(rec0_inj)
        with self.assertRaisesRegex(ValueError, r'shorter than expected'):
            check.verify_s9_odom(ref_odom, one_rec_odom, candidate1, target1)
        # Negative: timestamp changed between reference and candidate odom.bin
        bad_stamp_odom = self.root / 'bad_stamp.odom.bin'
        bad_stamp_odom.write_bytes(odom_struct.pack(6, 0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, *zeros_cov) + rec1_ref)
        with self.assertRaisesRegex(ValueError, r'timestamp unexpectedly changed'):
            check.verify_s9_odom(ref_odom, bad_stamp_odom, candidate, target0)
        # Negative: timestamp matches reference odom.bin but disagrees with S9 EV payload
        bad_ev_odom = self.root / 'bad_ev_stamp.odom.bin'
        bad_ev_odom.write_bytes(odom_struct.pack(6, 0, 2.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, *zeros_cov) + rec1_ref)
        with self.assertRaisesRegex(ValueError, r'timestamp differs from injected S9 EV'):
            check.verify_s9_odom(bad_ev_odom, bad_stamp_odom, candidate, target0)
        # Negative: negative s9_index or non-S9 target call
        with self.assertRaisesRegex(ValueError, r'invalid negative s9_index'):
            check.verify_s9_odom(ref_odom, inj_odom, candidate, dict(target0, s9_index=-1))
        with self.assertRaisesRegex(ValueError, r'not a valid S9 EV record'):
            check.verify_s9_odom(ref_odom, inj_odom, candidate, dict(target0, call=0))

    def test_cli_select_and_verify(self):
        script = REPO / 'tests/trace/check_j2_injections.py'
        proc = subprocess.run(
            ['python3', '-B', str(script), 'select', str(self.reference)],
            capture_output=True, text=True, check=False,
        )
        self.assertEqual(proc.returncode, 0, proc.stderr)
        targets = json.loads(proc.stdout)
        self.assertEqual(set(targets.keys()), {'s2b-points', 's6-imu', 's4g-cov', 's7-state', 's9-state'})
        targets_file = self.root / 'targets.json'
        targets_file.write_text(proc.stdout)

        # CLI verify: success on injected s9-state, failure on uninjected control.
        mutated = list(self.stages)
        call = targets['s9-state']['call']
        replace_field(mutated, call, 0, 'Q', int(targets['s9-state']['previous']['state_hash'], 16))
        replace_field(mutated, call, 24, 'd', 1.0)
        cand = self.root / 'cli_s9.bin'
        cand.write_bytes(wire(mutated))

        ok_ver = subprocess.run(
            ['python3', '-B', str(script), 'verify', str(self.reference), str(cand),
             str(self.config), 's9-state', str(targets_file)],
            capture_output=True, text=True, check=False,
        )
        self.assertEqual(ok_ver.returncode, 0, ok_ver.stderr)
        self.assertEqual(json.loads(ok_ver.stdout)['call'], call)

        bad_ver = subprocess.run(
            ['python3', '-B', str(script), 'verify', str(self.reference), str(self.reference),
             str(self.config), 's9-state', str(targets_file)],
            capture_output=True, text=True, check=False,
        )
        self.assertEqual(bad_ver.returncode, 1)

        # CLI verify-s9-odom: success on changed 352-byte odom, failure on unchanged odom.
        odom_struct = struct.Struct('<II7d36d')
        ref_odom = self.root / 'cli_ref.odom.bin'
        inj_odom = self.root / 'cli_inj.odom.bin'
        ref_odom.write_bytes(odom_struct.pack(5, 0, 2.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, *([0.0] * 36)))
        inj_odom.write_bytes(odom_struct.pack(5, 0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, *([0.0] * 36)))

        ok_odom = subprocess.run(
            ['python3', '-B', str(script), 'verify-s9-odom', str(ref_odom), str(inj_odom),
             str(cand), str(targets_file)],
            capture_output=True, text=True, check=False,
        )
        self.assertEqual(ok_odom.returncode, 0, ok_odom.stderr)
        self.assertTrue(json.loads(ok_odom.stdout)['matches_s9_ev'])

        bad_odom = subprocess.run(
            ['python3', '-B', str(script), 'verify-s9-odom', str(ref_odom), str(ref_odom),
             str(cand), str(targets_file)],
            capture_output=True, text=True, check=False,
        )
        self.assertEqual(bad_odom.returncode, 1)


if __name__ == '__main__':
    unittest.main()
