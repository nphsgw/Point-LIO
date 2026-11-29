"""J2 fixtures keep framing valid while breaking one source-to-input link."""
import hashlib
import io
from pathlib import Path
import struct
import tempfile
import unittest

import compare_trace as compare
import trace_format as tf
from test_trace_format import header, record


CONFIG = b"mapping:\n  extrinsic_est_en: false\n  gravity: [0.0, 0.0, -9.81]\n"
NONE = tf.NONE


def wire(stages):
    h = header()
    h = h[:-72] + hashlib.sha256(CONFIG).digest() + h[-40:]
    records = [record(s, k, call, f, g, p) for call, (s, k, f, g, p) in enumerate(stages)]
    return h + b''.join(records) + record(call=len(stages), payload=struct.pack('<BI', 0, len(stages)))


def initialization_frame():
    imu = struct.pack('<IBBII6d', 0, 0, 0, 1, 25, 1, 2, 3, 4, 5, 6)
    point = struct.pack('<5f', 1, 2, 3, 4, 5)
    sync = struct.pack('<IIddBB4d6I', 1, 1, 1, 1.005, 1, 1, 9.81, 0, 0, -9.81,
                       1, 0, NONE, 0, NONE, 0)
    return [
        (1, 3, NONE, NONE, imu),
        (3, 2, NONE, NONE, struct.pack('<II', 1, 1) + point + bytes(4)),
        (1, 3, NONE, NONE, struct.pack('<IBB', 1, 1, 0)),
        (2, 3, 0, NONE, sync),
        (5, 1, 0, NONE, struct.pack('<Bi6dII', 1, 1, *([0] * 6), 1, 0)),
        (5, 2, 0, NONE, struct.pack('<6dBiB', 4, 5, 6, 1, 2, 3, 0, 2, 1)),
        (4, 1, 0, NONE, struct.pack('<IQ', 0, tf.xxhash64(b''))),
        (4, 2, 0, NONE, struct.pack('<III', 0, 1, 1)),
    ]


def replace_field(stages, index, offset, fmt, *values):
    stage, kind, frame, group, payload = stages[index]
    payload = bytearray(payload)
    struct.pack_into('<' + fmt, payload, offset, *values)
    stages[index] = stage, kind, frame, group, bytes(payload)


def processing_frame():
    stages = initialization_frame()
    initial_point = stages[1][-1][8:28]
    state = struct.pack('<42d', *([0] * 3 + [1, 0, 0, 0, 1, 0, 0, 0, 1] * 2
                                 + [0] * 14 + [-9.81] + [0] * 6))
    covariance = struct.pack('<900d', *(0.0 if row != col else
                             0.01 if row < 21 else 0.0001 if row < 24 else 0.001
                             for row in range(30) for col in range(30)))
    state_hash = tf.xxhash64(state)
    cov_hash = tf.xxhash64(covariance)
    map_hash = 0x8877665544332211
    hashes = struct.pack('<QQ', state_hash, cov_hash)
    tail = state + hashes + bytes(2)
    replace_field(stages, 5, 49, 'iB', 102, 0)
    replace_field(stages, 6, 0, 'IQ', 1, tf.xxhash64(initial_point))
    stages[7] = (4, 2, 0, NONE, struct.pack('<I', 1) + initial_point + struct.pack('<III', 1, 1, 0))
    stages.extend([
        (6, 1, 0, NONE, struct.pack('<4d', 4, 5, 6, 9.81) + state + hashes[8:]),
        (6, 2, 0, NONE, b'\x02' + state + covariance + bytes(2)),
        (7, 1, 0, NONE, state + struct.pack('<I', 1) + initial_point + bytes(4)),
        (7, 2, 0, NONE, struct.pack('<4fBIIIQ', 1, 2, 3, 4, 1, 0, 1, 0, map_hash)),
    ])

    imu = struct.pack('<6d', 11, 12, 13, 14, 15, 16)
    points = b''.join(struct.pack('<5f', i, 2, 3, 4, 5) for i in range(5))
    indices = struct.pack('<5I', *range(5))
    imu_queue = struct.pack('<4I', 0, 2, 2, 1)
    stages.extend([
        (1, 3, NONE, NONE, struct.pack('<IBBII', 2, 0, 0, 4, 0) + imu),
        (3, 2, NONE, NONE, struct.pack('<II', 3, 5) + points + indices),
        (1, 3, NONE, NONE, struct.pack('<IBB', 3, 1, 0)),
        (2, 3, 1, NONE, struct.pack('<IIddBBI', 3, 3, 4.995, 5, 0, 0, 0) + imu_queue),
        (4, 1, 1, NONE, struct.pack('<IQ', 5, tf.xxhash64(points))),
        (4, 2, 1, NONE, struct.pack('<I', 5) + points + struct.pack('<II', 1, 5) + indices),
    ])
    # Distinct wire values for IMU, prediction/update times, cloud and map links.
    group = [
        (8, 1, struct.pack('<Bii3d', 1, -1, 0, 5, 0, 0) + imu_queue),
        (8, 2, imu_queue + struct.pack('<2d', 3, 2)),
        (9, 1, hashes + struct.pack('<dId', 3, 2, 4)),
        (9, 2, struct.pack('<2d', 1, 4) + tail),
        (10, 1, hashes + covariance + struct.pack('<Idd', 2, 4, 2)),
        (10, 2, struct.pack('<2d', 2, 4) + tail[:-2] + covariance + bytes(2)),
        (11, 1, hashes + imu),
        (11, 2, bytes(54) + tail[:-2] + covariance + bytes(2)),
        (12, 1, hashes + struct.pack('<2d', 4, 5) + imu_queue),
        (12, 2, struct.pack('<2d', 1, 5) + tail),
    ]
    world = b''.join(struct.pack('<4f', i, 20, 30, 4) for i in range(5))
    near = struct.pack('<BI', 1, 0)
    details = struct.pack('<3f', 1, 2, 3) + near + struct.pack('<d', 0.25) + bytes(4)
    group.extend([
        (13, 1, struct.pack('<IQQB', 0, state_hash, cov_hash, 1) + covariance
         + struct.pack('<iiIQBQ', -1, 0, 5, tf.xxhash64(points), 1, map_hash)),
        (13, 2, struct.pack('<BBBI', 1, 0, 2, 0) + details * 5 + world + tail + covariance + bytes(8)),
    ])
    stages.extend((s, k, 1, 0, p) for s, k, p in group)
    stages.extend([
        (14, 3, 1, NONE, struct.pack('<QdII7dB', state_hash, 5, 5, 0, *([0] * 6), 1, 0)),
        (15, 1, 1, NONE, struct.pack('<BIQQ', 1, 5, tf.xxhash64(world), tf.xxhash64(near * 5))),
        (15, 2, 1, NONE, struct.pack('<IIIQ', 0, 1, 0, map_hash)),
    ])
    return stages


class CompareTraceTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.config = Path(temp.name) / 'config.yaml'
        self.config.write_bytes(CONFIG)

    def test_correct_initialization(self):
        result = compare.check_j2(io.BytesIO(wire(initialization_frame())), self.config)
        self.assertEqual(result['records'], 8)
        self.assertEqual(result['frames'], 1)

    def test_first_mismatch_even_when_a_later_link_is_wrong(self):
        stages = initialization_frame()
        replace_field(stages, 4, 57, 'I', 1)  # S3a reads LiDAR rec instead of S1a IMU rec.
        replace_field(stages, 6, 4, 'Q', 0)  # The next call also has a wrong hash.
        trace = wire(stages)
        tf.check(io.BytesIO(trace))
        with self.assertRaisesRegex(ValueError, r'call=4 S3a IN.*IMU'):
            compare.check_j2(io.BytesIO(trace), self.config)

    def test_s2b_hash_must_match_empty_input_during_initialization(self):
        stages = initialization_frame()
        replace_field(stages, 6, 4, 'Q', tf.xxhash64(stages[1][-1][8:28]))
        trace = wire(stages)
        tf.check(io.BytesIO(trace))
        with self.assertRaisesRegex(ValueError, r'call=6 S2b IN.*points hash'):
            compare.check_j2(io.BytesIO(trace), self.config)

    def test_wrong_config(self):
        self.config.write_bytes(CONFIG.replace(b'-9.81', b'-9.80'))
        with self.assertRaisesRegex(ValueError, 'configuration SHA256'):
            compare.check_j2(io.BytesIO(wire(initialization_frame())), self.config)

    def test_processing_frame_statistics(self):
        result = compare.check_j2(io.BytesIO(wire(processing_frame())), self.config)
        self.assertEqual((result['frames'], result['processed_frames']), (2, 1))
        self.assertEqual((result['groups'], result['dt_cov_positive'], result['selected_s7']), (1, 1, 1))
        self.assertEqual(result['points_per_frame'], dict(min=5, p50=5, p95=5, max=5))
        self.assertEqual(result['s7_categories'], dict(failure_1=1))

    def test_wrong_links_preserve_record_format(self):
        mutations = [
            (6, 1, 0, 'd', (1,), 'S3b IN.*mean_acc'),
            (7, 1, 340, 'f', (9,), 'S3c IN.*points'),
            (8, 1, 17, 'd', (-0.0,), 'S0 IN.*times'),
            (9, 1, 0, 'Q', (0,), 'S4i IN.*state hash'),
            (9, 1, 24, 'I', (3,), 'S4i IN.*IMU rec'),
            (11, 1, 16, '6d', (14, 15, 16, 11, 12, 13), 'S6 IN.*IMU angular/acceleration'),
            (12, 1, 8, 'Q', (0,), 'S4g IN.*covariance hash'),
            (13, 1, 7233, 'Q', (0,), 'S7 IN.*group points hash'),
            (13, 1, 7242, 'Q', (0,), 'S7 IN.*map hash'),
            (14, 3, 0, 'Q', (0,), 'S9 EV.*state hash'),
            (15, 1, 5, 'Q', (0,), 'S8 IN.*world points hash'),
            (15, 1, 13, 'Q', (0,), 'S8 IN.*neighbors hash'),
        ]
        for stage, kind, offset, fmt, values, message in mutations:
            with self.subTest(message=message):
                stages = processing_frame()
                call = next(i for i, s in enumerate(stages) if s[:2] == (stage, kind))
                replace_field(stages, call, offset, fmt, *values)
                trace = wire(stages)
                tf.check(io.BytesIO(trace))
                with self.assertRaisesRegex(ValueError, fr'call={call} {message}'):
                    compare.check_j2(io.BytesIO(trace), self.config)

    def test_covariance_bytes_are_checked_at_the_affected_call(self):
        stages = processing_frame()
        call = next(i for i, s in enumerate(stages) if s[:2] == (10, 1))
        replace_field(stages, call, 16, 'd', 0.25)
        with self.assertRaisesRegex(ValueError, fr'call={call} S5 IN.*cov hash mismatch'):
            compare.check_j2(io.BytesIO(wire(stages)), self.config)

    def test_world_hash_uses_wire_bytes(self):
        stages = processing_frame()
        outlet = next(i for i, s in enumerate(stages) if s[:2] == (13, 2))
        inlet = next(i for i, s in enumerate(stages) if s[:2] == (15, 1))
        # Five point-detail records of 29 bytes precede the world points.
        start = 7 + 5 * 29
        replace_field(stages, outlet, start + 12, 'I', 0x7F800001)
        world = stages[outlet][-1][start:start + 5 * 16]
        replace_field(stages, inlet, 5, 'Q', tf.xxhash64(world))
        result = compare.check_j2(io.BytesIO(wire(stages)), self.config)
        self.assertEqual(result['groups'], 1)

    def test_first_s4i_must_use_the_imu_from_s0_out(self):
        stages = processing_frame()
        # Rec 0 and rec 2 are both accepted and now have the same time.
        replace_field(stages, 0, 6, 'II', 4, 0)
        s4i = next(i for i, s in enumerate(stages) if s[:2] == (9, 1))
        s5 = next(i for i, s in enumerate(stages) if s[:2] == (10, 1))
        s6 = next(i for i, s in enumerate(stages) if s[:2] == (11, 1))
        replace_field(stages, s4i, 24, 'I', 0)
        replace_field(stages, s5, 7216, 'I', 0)
        replace_field(stages, s6, 16, '6d', 1, 2, 3, 4, 5, 6)
        trace = wire(stages)
        tf.check(io.BytesIO(trace))
        with self.assertRaisesRegex(ValueError, fr'call={s4i} S4i IN.*IMU rec.*S0 OUT'):
            compare.check_j2(io.BytesIO(trace), self.config)

    def test_s4g_without_s4i_uses_the_whole_s0_out_queue(self):
        stages = [s for s in processing_frame() if s[0] not in (9, 10, 11)]
        s4g = next(i for i, s in enumerate(stages) if s[:2] == (12, 1))
        replace_field(stages, s4g, 16, 'd', 3)
        replace_field(stages, s4g + 1, 0, 'd', 2)
        self.assertEqual(compare.check_j2(io.BytesIO(wire(stages)), self.config)['groups'], 1)
        for offset, value in ((32, 2), (36, 0), (40, 0), (44, 2)):
            with self.subTest(offset=offset):
                mutated = stages.copy()
                replace_field(mutated, s4g, offset, 'I', value)
                trace = wire(mutated)
                tf.check(io.BytesIO(trace))
                with self.assertRaisesRegex(ValueError, fr'call={s4g} S4g IN.*IMU queue.*S0 OUT'):
                    compare.check_j2(io.BytesIO(trace), self.config)

    def test_second_s4i_can_use_the_next_imu_in_the_queue(self):
        stages = processing_frame()
        sync = next(i for i, s in enumerate(stages) if s[:3] == (2, 3, 1))
        replace_field(stages, sync, 4, 'I', 4)
        for i, stage in enumerate(stages):
            if stage[:3] in ((2, 3, 1), (8, 1, 1)):
                replace_field(stages, i, len(stage[-1]) - 4, 'I', 2)
            elif stage[:3] == (8, 2, 1):
                replace_field(stages, i, 12, 'I', 2)
        imu = struct.pack('<IBBII6d', 4, 0, 0, 4, 0, 21, 22, 23, 24, 25, 26)
        stages.insert(sync, (1, 3, NONE, NONE, imu))
        s4i = next(i for i, s in enumerate(stages) if s[:2] == (9, 1))
        s4g = next(i for i, s in enumerate(stages) if s[:2] == (12, 1))
        second = stages[s4i:s4i + 2]
        replace_field(second, 0, 16, 'dI', 4, 4)
        replace_field(second, 1, 0, 'd', 0)
        replace_field(stages, s4g, 32, '4I', 2, 4, NONE, 0)
        stages[s4g:s4g] = second
        report = compare.check_j2(io.BytesIO(wire(stages)), self.config)
        self.assertEqual((report['groups'], report['dt_cov_positive']), (1, 1))

    def test_format_checks_report_the_first_affected_call(self):
        cases = [
            (3, 2, 0, 'I', 29, 'S2a OUT.*rec'),
            (2, 3, 0, 'I', 0, 'S1b EV.*lidar_rec'),
            (9, 1, 28, 'd', 5, 'S4i IN.*IMU time'),
            (9, 2, 8, 'd', 4.25, 'S4i OUT.*predict_last'),
        ]
        for stage, kind, offset, fmt, value, message in cases:
            with self.subTest(message=message):
                stages = processing_frame()
                call = next(i for i, s in enumerate(stages) if s[:2] == (stage, kind))
                replace_field(stages, call, offset, fmt, value)
                with self.assertRaisesRegex(ValueError, fr'call={call} {message}'):
                    compare.check_j2(io.BytesIO(wire(stages)), self.config)

    def test_missing_map_hash_reports_the_first_s7_call(self):
        stages = processing_frame()
        s7 = next(i for i, s in enumerate(stages) if s[:2] == (13, 1))
        stage, kind, frame, group, payload = stages[s7]
        stages[s7] = stage, kind, frame, group, payload[:-9] + b'\0'
        with self.assertRaisesRegex(ValueError, fr'call={s7} S7 IN.*map hash presence'):
            compare.check_j2(io.BytesIO(wire(stages)), self.config)

    def test_s8_without_insertions_or_evictions_must_preserve_map_hash(self):
        stages = processing_frame()
        s8 = next(i for i, s in enumerate(stages) if s[:2] == (15, 2))
        map_hash = struct.unpack_from('<Q', stages[s8][-1], 12)[0]
        self.assertEqual(compare.check_j2(io.BytesIO(wire(stages)), self.config)['groups'], 1)
        replace_field(stages, s8, 12, 'Q', map_hash ^ 1)
        trace = wire(stages)
        tf.check(io.BytesIO(trace))
        with self.assertRaisesRegex(ValueError, fr'call={s8} S8 OUT.*map hash'):
            compare.check_j2(io.BytesIO(trace), self.config)

    def test_report_includes_thinning_parameters_and_selected_categories(self):
        trace = wire(processing_frame())
        for interval in (1, 64):
            with self.subTest(interval=interval):
                header_end = len(header())
                configured = trace[:header_end - 8] + struct.pack('<I', interval) + trace[header_end - 4:]
                report = compare.check_j2(io.BytesIO(configured), self.config)
                self.assertEqual((report['interval'], report['first']), (interval, 100))
                self.assertEqual(report['selected_s7_by_category'], dict(failure_1=1))


if __name__ == '__main__':
    unittest.main()
