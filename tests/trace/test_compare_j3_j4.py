"""Contract and unit tests for J3/J4 trace comparisons and J3/J4/J5 injection prep."""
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


def rich_processing_frame():
    """Build a valid full trace with S7 plane-fit details and S8 insertions/evictions."""
    stages = processing_frame()
    # Add S7 point details with next_candidate, outside_candidate, and plane fit so all
    # J3 and J3-exception fields are exercised.
    s7_out_idx = next(i for i, s in enumerate(stages) if s[:2] == (13, 2))
    s7_in_idx = next(i for i, s in enumerate(stages) if s[:2] == (13, 1))
    s8_in_idx = next(i for i, s in enumerate(stages) if s[:2] == (15, 1))
    s8_out_idx = next(i for i, s in enumerate(stages) if s[:2] == (15, 2))

    # Build 5-neighbor fitted plane point detail for 5 points:
    # PQ(3f) + NEAR(B + 5I) + dists(5d) + has_next(B)+next_d(d) + has_out(B)+out_d(d)
    # + fitted(B)+plane(B)+pabcd(4f)+res(f)+pd2(f) + accepted(B)
    near5 = struct.pack('<B5I', 5, 0, 1, 2, 3, 4)
    dists5 = struct.pack('<5d', 0.1, 0.2, 0.3, 0.4, 0.5)
    detail = (
        struct.pack('<3f', 1.0, 2.0, 3.0)
        + near5
        + dists5
        + struct.pack('<BdBd', 1, 0.6, 1, 26.0)
        + struct.pack('<BB4fffB', 1, 1, 0.0, 0.0, 1.0, -3.0, 0.01, 0.02, 1)
    )
    world = b''.join(struct.pack('<4f', float(i), 20.0, 30.0, 4.0) for i in range(5))
    state = struct.pack('<42d', *([0] * 3 + [1, 0, 0, 0, 1, 0, 0, 0, 1] * 2
                                  + [0] * 14 + [-9.81] + [0] * 6))
    covariance = struct.pack('<900d', *(0.0 if r != c else
                             0.01 if r < 21 else 0.0001 if r < 24 else 0.001
                             for r in range(30) for c in range(30)))
    state_hash = tf.xxhash64(state)
    cov_hash = tf.xxhash64(covariance)
    z = struct.pack('<I5d', 5, *([0.25] * 5))
    hx = struct.pack('<I60d', 5, *([0.5] * 60))
    stages[s7_out_idx] = (
        13, 2, 1, 0,
        struct.pack('<BBBI', 1, 1, 0, 5)
        + detail * 5
        + world
        + state
        + struct.pack('<QQBB', state_hash, cov_hash, 0, 0)
        + covariance
        + z
        + hx,
    )
    stages[s8_in_idx] = (
        15, 1, 1, NONE,
        struct.pack('<BIQQ', 1, 5, tf.xxhash64(world), tf.xxhash64(near5 * 5)),
    )
    # S8 OUT with 1 inserted index and 1 evicted cell.
    stages[s8_out_idx] = (
        15, 2, 1, NONE,
        struct.pack('<IIIIiiiIQ', 1, 0, 1, 1, 1, 2, 3, 4, 0x1122334455667788),
    )
    return stages


class CompareJ3J4Tests(unittest.TestCase):
    def setUp(self):
        self.stages = rich_processing_frame()
        self.trace = wire(self.stages)
        tf.check(io.BytesIO(self.trace))

    def test_identical_traces_pass_j3_and_j4(self):
        r3 = compare.check_j3(io.BytesIO(self.trace), io.BytesIO(self.trace))
        r4 = compare.check_j4(io.BytesIO(self.trace), io.BytesIO(self.trace))
        self.assertEqual(r3['mismatches'], 0)
        self.assertEqual(r4['mismatches'], 0)
        self.assertGreater(r3['compared'], 0)
        self.assertGreater(r4['compared'], 0)

    def test_j3_detects_discrete_fields_across_stages(self):
        # (stage, kind, mutator, expected_regex)
        def mut_s2a_curv(p):
            b = bytearray(p)
            struct.pack_into('<f', b, 8 + 16, 99.0)
            return bytes(b)

        def mut_s2a_src(p):
            b = bytearray(p)
            n, = struct.unpack_from('<I', b, 4)
            struct.pack_into('<I', b, 8 + 20 * n, 7)
            return bytes(b)

        def mut_s2b_assign(p):
            b = bytearray(p)
            struct.pack_into('<I', b, len(b) - 4, 99)
            return bytes(b)

        def mut_s3a_n(p):
            b = bytearray(p)
            struct.pack_into('<i', b, 49, 999)
            return bytes(b)

        def mut_s3b_branch(p):
            b = bytearray(p)
            b[0] = 0
            return bytes(b)

        def mut_s3c_created(p):
            return p[:16] + b'\x00'

        def mut_s3c_map_hash(p):
            b = bytearray(p)
            h, = struct.unpack_from('<Q', b, len(b) - 8)
            struct.pack_into('<Q', b, len(b) - 8, h ^ 1)
            return bytes(b)

        def mut_s6_satu(p):
            b = bytearray(p)
            b[0] = 1
            return bytes(b)

        def mut_s7_valid(p):
            b = bytearray(p)
            b[1] = 0
            return bytes(b)

        def mut_s7_near(p):
            b = bytearray(p)
            # header(7) + PQ(12) + count(1) -> first neighbor pid at offset 20
            struct.pack_into('<I', b, 20, 999)
            return bytes(b)

        def mut_s8_evicted(p):
            b = bytearray(p)
            # count(4) + idx(4) + first_pid(4) + ev_count(4) + key_x(4) -> offset 16
            struct.pack_into('<i', b, 16, 99)
            return bytes(b)

        cases = [
            (3, 2, mut_s2a_curv, r'S2a OUT.*curvature'),
            (3, 2, mut_s2a_src, r'S2a OUT.*source_indices'),
            (4, 2, mut_s2b_assign, r'S2b OUT.*voxel_assignment'),
            (5, 2, mut_s3a_n, r'S3a OUT.*N'),
            (6, 2, mut_s3b_branch, r'S3b OUT.*branch'),
            (7, 2, mut_s3c_created, r'S3c OUT.*created'),
            (7, 2, mut_s3c_map_hash, r'S3c OUT.*map_hash'),
            (11, 2, mut_s6_satu, r'S6 OUT.*satu_check'),
            (13, 2, mut_s7_valid, r'S7 OUT.*valid'),
            (13, 2, mut_s7_near, r'S7 OUT.*point_details'),
            (15, 2, mut_s8_evicted, r'S8 OUT.*evicted'),
        ]
        for stage, kind, mutator, regex in cases:
            with self.subTest(regex=regex):
                mutated = list(self.stages)
                call = next(i for i, s in enumerate(mutated) if s[:2] == (stage, kind))
                s, k, f, g, p = mutated[call]
                mutated[call] = (s, k, f, g, mutator(p))
                with self.assertRaisesRegex(ValueError, fr'call={call} {regex}'):
                    compare.check_j3(io.BytesIO(self.trace), io.BytesIO(wire(mutated)))

    def test_j3_ignores_s7_exception_fields(self):
        # Changing S7 per-point exception fields (PQ, distances, pabcd, residual, pd2)
        # must NOT cause J3 to fail (spec §4.3, plan §3.6).
        mutated = list(self.stages)
        call = next(i for i, s in enumerate(mutated) if s[:2] == (13, 2))
        s, k, f, g, p = mutated[call]
        b = bytearray(p)
        # PQ x at offset 7
        struct.pack_into('<f', b, 7, 123.0)
        # First neighbor distance at offset 7 + 12 + 1 + 20 = 40
        struct.pack_into('<d', b, 40, 9.99)
        # next_distance at offset 40 + 40 + 1 = 81
        struct.pack_into('<d', b, 81, 8.88)
        # outside_distance at offset 81 + 8 + 1 = 90
        struct.pack_into('<d', b, 90, 77.7)
        # pabcd[0], residual, pd2 at offset 90 + 8 + 2 = 100
        struct.pack_into('<4fff', b, 100, 0.5, 0.5, 0.5, -1.0, 0.05, 0.09)
        mutated[call] = (s, k, f, g, bytes(b))
        result = compare.check_j3(io.BytesIO(self.trace), io.BytesIO(wire(mutated)))
        self.assertEqual(result['mismatches'], 0)

    def test_j4_detects_numeric_fields_and_nan(self):
        cases = [
            (3, 2, 8, 'f', 9.5, r'S2a OUT.*points'),
            (4, 2, 4, 'f', 9.5, r'S2b OUT.*points'),
            (5, 2, 0, 'd', 9.5, r'S3a OUT.*mean_acc'),
            (6, 2, 1, 'd', 9.5, r'S3b OUT.*state'),
            (7, 2, 0, 'f', 9.5, r'S3c OUT.*world_points'),
            (9, 2, 16, 'd', 9.5, r'S4i OUT.*state'),
            (10, 2, 16 + 336 + 16, 'd', 9.5, r'S5 OUT.*cov'),
            (11, 2, 6, 'd', 9.5, r'S6 OUT.*z_IMU'),
            (12, 2, 16, 'd', 9.5, r'S4g OUT.*state'),
            (14, 3, 24, 'd', 9.5, r'S9 EV.*pos'),
            (14, 3, 48, 'd', 0.5, r'S9 EV.*quat'),
        ]
        for stage, kind, offset, fmt, value, regex in cases:
            with self.subTest(regex=regex):
                mutated = list(self.stages)
                call = next(i for i, s in enumerate(mutated) if s[:2] == (stage, kind))
                replace_field(mutated, call, offset, fmt, value)
                with self.assertRaisesRegex(ValueError, fr'call={call} {regex}'):
                    compare.check_j4(io.BytesIO(self.trace), io.BytesIO(wire(mutated)))

        # S7 OUT J4 fields: world_points, state, cov, z, h_x
        s7_call = next(i for i, s in enumerate(self.stages) if s[:2] == (13, 2))
        _, pw_start = compare.j3_s7_discrete_points(self.stages[s7_call][4], 5)
        pw_end = pw_start + 5 * 16
        state_end = pw_end + 336
        cov_start = state_end + 18
        cov_end = cov_start + 7200
        z_start = cov_end + 4
        hx_start = z_start + 5 * 8 + 4
        s7_cases = [
            (pw_start, 'f', 9.5, r'S7 OUT.*world_points'),
            (pw_end, 'd', 9.5, r'S7 OUT.*state'),
            (cov_start, 'd', 9.5, r'S7 OUT.*cov'),
            (z_start, 'd', 9.5, r'S7 OUT.*z'),
            (hx_start, 'd', 9.5, r'S7 OUT.*h_x'),
        ]
        for offset, fmt, value, regex in s7_cases:
            with self.subTest(regex=regex):
                mutated = list(self.stages)
                replace_field(mutated, s7_call, offset, fmt, value)
                with self.assertRaisesRegex(ValueError, fr'call={s7_call} {regex}'):
                    compare.check_j4(io.BytesIO(self.trace), io.BytesIO(wire(mutated)))

        # f32 4-ulp perturbation on S3c world_points must be detected by J4.
        s3c_call = next(i for i, s in enumerate(self.stages) if s[:2] == (7, 2))
        orig_bits, = struct.unpack_from('<I', self.stages[s3c_call][4], 0)
        mut_ulp = list(self.stages)
        replace_field(mut_ulp, s3c_call, 0, 'I', orig_bits + 4)
        with self.assertRaisesRegex(ValueError, fr'call={s3c_call} S3c OUT.*world_points'):
            compare.check_j4(io.BytesIO(self.trace), io.BytesIO(wire(mut_ulp)))

        # Signed zero (-0.0 vs +0.0) must be detected by J4 bit comparison.
        s4g_call = next(i for i, s in enumerate(self.stages) if s[:2] == (12, 2))
        neg_zero = list(self.stages)
        replace_field(neg_zero, s4g_call, 16, 'd', -0.0)
        with self.assertRaisesRegex(ValueError, fr'call={s4g_call} S4g OUT.*state'):
            compare.check_j4(io.BytesIO(self.trace), io.BytesIO(wire(neg_zero)))

        # NaN and Inf in candidate must fail J4 even if reference has identical bits.
        for bad_val in (float('nan'), float('inf'), float('-inf')):
            with self.subTest(bad_val=bad_val):
                bad_stages = list(self.stages)
                replace_field(bad_stages, s4g_call, 16, 'd', bad_val)
                bad_trace = wire(bad_stages)
                with self.assertRaisesRegex(ValueError, fr'call={s4g_call} S4g OUT.*non-finite'):
                    compare.check_j4(io.BytesIO(bad_trace), io.BytesIO(bad_trace))

    def test_j4_detects_registered_estimator_perturbations(self):
        def fixed_perturb(stage, fields, fmt):
            call = next(i for i, record in enumerate(self.stages) if record[:2] == (stage, 2))
            payload = self.stages[call][4]
            candidates = []
            item_size = struct.calcsize('<' + fmt)
            for name, start, count in fields:
                for index in range(count):
                    offset = start + index * item_size
                    value, = struct.unpack_from('<' + fmt, payload, offset)
                    candidates.append((abs(value), offset, value, name))
            _, offset, value, name = max(candidates)
            mutated = list(self.stages)
            if fmt == 'd':
                self.assertNotEqual(value, 0.0)
                replace_field(mutated, call, offset, 'd', value + abs(value) * 1e-9)
            else:
                self.assertGreater(value, 0.0)
                bits, = struct.unpack_from('<I', payload, offset)
                replace_field(mutated, call, offset, 'I', bits + 4)
            with self.assertRaisesRegex(ValueError, fr'call={call} .*OUT.*{name}'):
                compare.check_j4(io.BytesIO(self.trace), io.BytesIO(wire(mutated)))

        # The B trace transport compares bits. The prediction component
        # comparator checks the registered nonzero bounds separately.
        for stage in (9, 12):
            fixed_perturb(stage, [('state', 16, 42)], 'd')
        fixed_perturb(10, [('cov', 16 + 336 + 16, 900)], 'd')
        fixed_perturb(11, [('z_IMU', 6, 6), ('state', 54, 42), ('cov', 406, 900)], 'd')
        s7 = next(record[4] for record in self.stages if record[:2] == (13, 2))
        _, pw_start = compare.j3_s7_discrete_points(s7, 5)
        state_start = pw_start + 5 * 16
        covariance_start = state_start + 336 + 18
        z_count_start = covariance_start + 7200
        fixed_perturb(13, [('state', state_start, 42), ('cov', covariance_start, 900),
                           ('z', z_count_start + 4, 5), ('h_x', z_count_start + 48, 60)], 'd')
        fixed_perturb(13, [('world_points', pw_start, 20)], 'f')

    def test_j4_s7_unselected_exclusion_and_selected_mismatch_and_truncation(self):
        # Spec §5.4: unselected S7 (selected=0) is excluded from J4 comparison.
        s7_in_call = next(i for i, s in enumerate(self.stages) if s[:2] == (13, 1))
        s7_out_call = next(i for i, s in enumerate(self.stages) if s[:2] == (13, 2))
        unselected_ref = list(self.stages)
        s, k, f, g, p_in = unselected_ref[s7_in_call]
        unselected_ref[s7_in_call] = (s, k, f, g, p_in[:20] + b'\x00' + p_in[21 + 7200:])
        s, k, f, g, p_out = unselected_ref[s7_out_call]
        _, pw_start = compare.j3_s7_discrete_points(p_out, 5)
        tail_end = pw_start + 5 * 16 + 336 + 18
        unselected_ref[s7_out_call] = (s, k, f, g, b'\x00' + p_out[1:tail_end])

        unselected_cand = list(unselected_ref)
        replace_field(unselected_cand, s7_out_call, pw_start, 'f', 999.0)
        r4 = compare.check_j4(io.BytesIO(wire(unselected_ref)), io.BytesIO(wire(unselected_cand)))
        self.assertEqual(r4['mismatches'], 0)

        # Mismatched selected flag on S7 OUT must fail J4 instead of silently truncating zip().
        bad_sel = list(self.stages)
        bad_sel[s7_out_call] = (s, k, f, g, b'\x00' + p_out[1:tail_end])
        with self.assertRaisesRegex(ValueError, fr'call={s7_out_call} S7 OUT.*selected differs'):
            compare.check_j4(io.BytesIO(self.trace), io.BytesIO(wire(bad_sel)))

        # Truncated payload inside S4g OUT must raise ValueError, not TypeError.
        trunc = list(self.stages)
        s4g_call = next(i for i, s in enumerate(trunc) if s[:2] == (12, 2))
        s, k, f, g, p = trunc[s4g_call]
        trunc[s4g_call] = (s, k, f, g, p[:21])
        with self.assertRaisesRegex(ValueError, fr'call={s4g_call} S4g OUT.*truncated payload'):
            compare.check_j4(io.BytesIO(self.trace), io.BytesIO(wire(trunc)))

    def test_prepare_j345_injections_anchors(self):
        import prepare_j345_injections as prep

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            for rel in (
                'src/Estimator.cpp',
                'src/IMU_Processing.cpp',
                'src/laserMapping.cpp',
                'include/ivox/ivox3d.h',
                'include/IKFoM/IKFoM_toolkit/esekfom/esekfom.hpp',
                'include/IKFoM/IKFoM_toolkit/mtk/types/SOn.hpp',
            ):
                dst = root / rel
                dst.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(REPO / rel, dst)
            prep.prepare(root)
            with self.assertRaises(ValueError):
                prep.prepare(root)

    def test_cli_j3_and_j4(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / 'trace.bin'
            p.write_bytes(self.trace)
            script = REPO / 'tests/trace/compare_trace.py'
            for cmd in ('j3', 'j4'):
                proc = subprocess.run(
                    ['python3', '-B', str(script), cmd, str(p), str(p)],
                    capture_output=True, text=True, check=False,
                )
                self.assertEqual(proc.returncode, 0, proc.stderr)
                self.assertEqual(json.loads(proc.stdout)['mismatches'], 0)

            # Mismatched traces must return exit=1 with prefixed stderr message.
            bad_j3 = list(self.stages)
            s6_call = next(i for i, s in enumerate(bad_j3) if s[:2] == (11, 2))
            replace_field(bad_j3, s6_call, 0, 'B', 1)
            p_j3 = Path(tmp) / 'bad_j3.bin'
            p_j3.write_bytes(wire(bad_j3))
            r3 = subprocess.run(
                ['python3', '-B', str(script), 'j3', str(p), str(p_j3)],
                capture_output=True, text=True, check=False,
            )
            self.assertEqual(r3.returncode, 1)
            self.assertIn(f'J3: call={s6_call} S6 OUT', r3.stderr)

            bad_j4 = list(self.stages)
            s9_call = next(i for i, s in enumerate(bad_j4) if s[:2] == (14, 3))
            replace_field(bad_j4, s9_call, 24, 'd', 9.5)
            p_j4 = Path(tmp) / 'bad_j4.bin'
            p_j4.write_bytes(wire(bad_j4))
            r4 = subprocess.run(
                ['python3', '-B', str(script), 'j4', str(p), str(p_j4)],
                capture_output=True, text=True, check=False,
            )
            self.assertEqual(r4.returncode, 1)
            self.assertIn(f'J4: call={s9_call} S9 EV', r4.stderr)


if __name__ == '__main__':
    unittest.main()
