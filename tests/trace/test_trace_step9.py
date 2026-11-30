"""Regression tests for BL-017 and the trace portion of J5."""
import argparse
import io
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest

import compare_trace as compare
import trace_format as tf
from test_compare_trace import processing_frame, wire
from test_trace_format import header, record


TERMINAL_SIZE = 23
RECORD_HEADER = struct.Struct('<BBIIII')

# Offsets within the recorded payloads. Each replacement violates a stage's
# own contract while keeping the outer record length and identifiers intact.
FIELD_MUTATIONS = {
    (1, 3): (4, b'\x02'),                  # S1a record type
    (2, 3): (24, b'\x02'),                 # S1b needs initialization
    (3, 2): (4, b'\xff' * 4),              # S2a point count
    (4, 2): (0, b'\xff' * 4),              # S2b point count
    (5, 1): (0, b'\x02'),                  # S3a first-frame flag
    (6, 2): (0, b'\xff'),                  # S3b branch
    (7, 1): (42 * 8, b'\xff' * 4),         # S3c point count
    (8, 1): (0, b'\x02'),                  # S0 first-group flag
    (9, 2): (16 + 42 * 8, None),           # S4i state hash
    (10, 1): (8, None),                    # S5 covariance hash
    (11, 2): (0, b'\x02'),                 # S6 saturation flag
    (12, 2): (16 + 42 * 8, None),          # S4g state hash
    (13, 1): (20, b'\x02'),                # S7 covariance selection
    (14, 3): (80, b'\xff'),                # S9 output branch
    (15, 1): (0, b'\x02'),                 # S8 called flag
}


def first_payload_offsets(trace):
    offsets = {}
    stream = io.BytesIO(trace)
    tf.read_header(stream)
    while True:
        stage, kind, _, _, _, length = RECORD_HEADER.unpack(tf.exact(stream, RECORD_HEADER.size))
        if stage == 255:
            return offsets
        offsets.setdefault((stage, kind), stream.tell())
        stream.seek(length, io.SEEK_CUR)


def expect_rejection(check, trace, message):
    try:
        check(io.BytesIO(trace))
    except ValueError as exc:
        if message not in str(exc):
            raise AssertionError(f'expected {message!r}, got {exc!s}') from exc
    else:
        raise AssertionError(f'{message}: accepted damaged trace')


def check_contract(path, config):
    trace = bytearray(path.read_bytes())
    offsets = first_payload_offsets(trace)

    def compare_j2(stream):
        return compare.check_j2(stream, config)

    assert tf.check(io.BytesIO(trace))[2] == 0
    assert compare_j2(io.BytesIO(trace))['processed_frames'] > 0
    for key, (relative, replacement) in FIELD_MUTATIONS.items():
        start = offsets[key] + relative
        if replacement is None:
            replacement = bytes((trace[start] ^ 1,))
        end = start + len(replacement)
        original = trace[start:end]
        trace[start:end] = replacement
        for check in (tf.check, compare_j2):
            expect_rejection(check, trace, tf.STAGE_NAMES[key[0]])
        trace[start:end] = original
    # The S2b IN hash has valid framing. Its link to S2a is a J2 contract.
    hash_byte = offsets[4, 1] + 4
    trace[hash_byte] ^= 1
    expect_rejection(compare_j2, trace, 'points hash differs from S2a OUT / empty input')
    trace[hash_byte] ^= 1
    for size, message in (
        (1, 'truncated trace'),
        (TERMINAL_SIZE, 'missing terminal record'),
    ):
        damaged = trace[:-size]
        for check in (tf.check, compare_j2):
            expect_rejection(check, damaged, message)
    short_record = trace[:offsets[1, 3] + 1]
    for check in (tf.check, compare_j2):
        expect_rejection(check, short_record, 'S1a EV')
    print(f'Contract: clean trace and {len(FIELD_MUTATIONS)} damaged stage payloads checked by both tools')


def check_bl017(full, divergence, lidar_rec):
    map_frame = None
    active_frame = None
    preprocessed = None
    accepted = False
    voxel_in = None
    last = None

    def observe(stage, kind, call, frame, group, payload, data):
        nonlocal map_frame, active_frame, preprocessed, accepted, voxel_in, last
        if stage == 3 and data['rec'] == lidar_rec:
            preprocessed = data['n']
        elif stage == 1 and data['rec'] == lidar_rec:
            accepted = data['type'] == 1 and data['result'] == 0
        elif stage == 2 and data['lidar_rec'] == lidar_rec:
            active_frame = frame
        elif (stage, kind) == (7, 2) and data['created']:
            map_frame = frame
        elif (stage, kind) == (4, 1) and frame == active_frame:
            voxel_in = data['n']
        last = stage, kind, frame, data.get('n')

    with full.open('rb') as stream:
        _, _, reason = tf.check(stream, on_record=observe)
    assert reason == 1
    assert accepted and preprocessed == voxel_in and voxel_in > 0
    assert map_frame is not None and map_frame < active_frame
    assert last == (4, 2, active_frame, 0), last
    for path in (full, divergence):
        with path.open('rb') as stream:
            result = compare.check_j5(stream)
        assert result['terminal_reason'] == 1 and result['diverged'], result
        assert result['trace_error'] is None, result
    print(f'BL-017: rec {lidar_rec}, frame {active_frame}, S2b {voxel_in} -> 0, reason 1 before S0')


def check_initialization_with_zero_voxels(path):
    expected = {61: ['S2b', 'S3b', 'S3c'], 64: ['S2b', 'S3c']}
    observed = {rec: [] for rec in expected}
    frame_recs = {}

    def observe(stage, kind, call, frame, group, payload, data):
        if stage == 2:
            frame_recs[frame] = data['lidar_rec']
        if (stage, kind) == (7, 2):
            assert not data['created'], f'frame {frame}: test cloud reached map insertion'
        rec = frame_recs.get(frame)
        if rec not in observed:
            return
        if (stage, kind) == (4, 1):
            assert data['n'] > 0, f'rec {rec}: S2b input is empty'
        elif kind == 2 and stage in (4, 6, 7):
            if stage == 4:
                assert data['n'] == 0, f'rec {rec}: S2b output is nonempty'
            observed[rec].append(tf.STAGE_NAMES[stage])

    with path.open('rb') as stream:
        _, _, reason = tf.check(stream, on_record=observe)
    assert reason == 0, f'initialization stopped with terminal reason {reason}'
    assert observed == expected, observed
    print('BL-017 initialization: rec 61 continued to S3b/S3c; rec 64 continued to S3c')


def with_terminal_reason(trace, reason):
    return trace[:-5] + bytes((reason,)) + trace[-4:]


def zero_voxels(stages, frame, input_n):
    index = next(i for i, row in enumerate(stages) if row[:3] == (4, 2, frame))
    stages[index] = (*stages[index][:4], struct.pack('<3I', 0, 1, 1) + struct.pack('<I', tf.NONE) * input_n)
    return index


def s3b_flags(state_bad, cov_bad, mode):
    if mode == 1:
        return header(mode) + record(6, 2, 8, 0, payload=bytes((state_bad, cov_bad)))
    stages = processing_frame()
    index = next(i for i, row in enumerate(stages) if row[:2] == (6, 2))
    stage, kind, frame, group, payload = stages[index]
    data = bytearray(payload)
    if state_bad:
        struct.pack_into('<d', data, 1, float('nan'))
    if cov_bad:
        struct.pack_into('<d', data, 1 + 42 * 8, float('inf'))
    data[-2:] = bytes((state_bad, cov_bad))
    stages[index] = (stage, kind, frame, group, bytes(data))
    return wire(stages)[:-TERMINAL_SIZE]


def terminal(prefix, mode, reason=0):
    count = len(processing_frame()) if mode == 0 else 1
    call = count if mode == 0 else 9
    return prefix + record(call=call, payload=struct.pack('<BI', reason, count))


class TraceStep9Tests(unittest.TestCase):
    def test_zero_voxels_stop_before_s0_after_map_creation(self):
        stages = processing_frame()
        index = zero_voxels(stages, frame=1, input_n=5)
        prefix = stages[:index + 1]
        continued = stages[:index + 2]
        self.assertEqual(tf.check(io.BytesIO(with_terminal_reason(wire(prefix), 1)))[2], 1)
        with self.assertRaisesRegex(ValueError, 'empty S2b output'):
            tf.check(io.BytesIO(with_terminal_reason(wire(continued), 1)))
        with self.assertRaisesRegex(ValueError, 'empty S2b output'):
            tf.check(io.BytesIO(wire(prefix)))

    def test_zero_voxels_can_continue_through_s3b_and_s3c(self):
        stages = processing_frame()
        index = next(i for i, row in enumerate(stages) if row[:3] == (4, 2, 0))
        stages[index] = (*stages[index][:4], struct.pack('<4I', 0, 1, 1, tf.NONE))
        self.assertEqual(tf.check(io.BytesIO(wire(stages)))[2], 0)

    def test_j5_rejects_reason_one_outside_bl017_stop(self):
        stages = processing_frame()
        active_voxel = next(i for i, row in enumerate(stages) if row[:3] == (4, 2, 1))
        empty_init = processing_frame()
        init_voxel = zero_voxels(empty_init, frame=0, input_n=1)
        for rows in (stages, stages[:active_voxel + 1], empty_init[:init_voxel + 1]):
            with self.subTest(records=len(rows)):
                trace = with_terminal_reason(wire(rows), 1)
                result = compare.check_j5(io.BytesIO(trace))
                self.assertIsNone(result['terminal_reason'])
                self.assertIn('terminal reason 1', result['trace_error'])
                self.assertTrue(result['abnormal_end'])
                self.assertTrue(result['diverged'])

    def test_format_cli_verifies_reason_one(self):
        stages = processing_frame()
        complete = with_terminal_reason(wire(stages), 1)
        index = zero_voxels(stages, frame=1, input_n=5)
        stopped = with_terminal_reason(wire(stages[:index + 1]), 1)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'trace.bin'
            for trace, exit_code in ((complete, 1), (stopped, 0)):
                with self.subTest(exit_code=exit_code):
                    path.write_bytes(trace)
                    result = subprocess.run([sys.executable, '-B', tf.__file__, 'check', str(path)],
                                            capture_output=True, text=True)
                    self.assertEqual(result.returncode, exit_code, result.stderr)
                    if exit_code:
                        self.assertIn('terminal reason 1', result.stderr)

    def test_j5_counts_each_flag_and_affected_record_in_both_modes(self):
        for mode in (0, 1):
            for state_bad, cov_bad in ((0, 0), (1, 0), (0, 1), (1, 1)):
                with self.subTest(mode=mode, state=state_bad, covariance=cov_bad):
                    trace = terminal(s3b_flags(state_bad, cov_bad, mode), mode)
                    result = compare.check_j5(io.BytesIO(trace))
                    self.assertEqual(result['nonfinite_records'], state_bad or cov_bad)
                    self.assertEqual(result['state_nonfinite_records'], state_bad)
                    self.assertEqual(result['covariance_nonfinite_records'], cov_bad)
                    self.assertEqual(result['terminal_reason'], 0)
                    self.assertFalse(result['abnormal_end'])
                    self.assertEqual(result['diverged'], bool(state_bad or cov_bad))
                    self.assertEqual(result['first_nonfinite'] is None, not (state_bad or cov_bad))
                    if result['first_nonfinite']:
                        self.assertEqual(result['first_nonfinite']['stage'], 'S3b')

    def test_j5_abnormal_end_in_both_modes(self):
        for mode in (0, 1):
            prefix = s3b_flags(0, 0, mode)
            for reason in (1, 2):
                with self.subTest(mode=mode, reason=reason):
                    if mode == 0 and reason == 1:
                        stages = processing_frame()
                        index = zero_voxels(stages, frame=1, input_n=5)
                        trace = with_terminal_reason(wire(stages[:index + 1]), reason)
                    else:
                        trace = terminal(prefix, mode, reason)
                    result = compare.check_j5(io.BytesIO(trace))
                    self.assertEqual(result['terminal_reason'], reason)
                    self.assertTrue(result['abnormal_end'])
                    self.assertTrue(result['diverged'])
                    self.assertIsNone(result['trace_error'])
            for trace, error in (
                (prefix, 'missing terminal record'),
                (terminal(prefix, mode, 3), 'invalid terminal reason'),
                (terminal(prefix, mode)[:-1], 'truncated'),
            ):
                with self.subTest(mode=mode, error=error):
                    result = compare.check_j5(io.BytesIO(trace))
                    self.assertIsNone(result['terminal_reason'])
                    self.assertTrue(result['abnormal_end'])
                    self.assertTrue(result['diverged'])
                    self.assertIn(error, result['trace_error'])

    def test_j5_keeps_nonfinite_evidence_when_terminal_is_missing(self):
        result = compare.check_j5(io.BytesIO(s3b_flags(1, 0, 1)))
        self.assertEqual(result['nonfinite_records'], 1)
        self.assertEqual(result['first_nonfinite']['call'], 8)
        self.assertTrue(result['abnormal_end'])
        self.assertTrue(result['diverged'])

    def test_j5_rejects_invalid_divergence_flag(self):
        result = compare.check_j5(io.BytesIO(terminal(s3b_flags(2, 0, 1), 1)))
        self.assertIsNone(result['terminal_reason'])
        self.assertTrue(result['abnormal_end'])
        self.assertTrue(result['diverged'])
        self.assertIn('invalid boolean', result['trace_error'])


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--integration', type=Path, metavar='FIXTURES')
    parser.add_argument('--config', type=Path)
    parser.add_argument('--lidar-rec', type=int)
    args, remaining = parser.parse_known_args()
    if args.integration is None:
        unittest.main(argv=[__file__, *remaining])
    else:
        if args.config is None or args.lidar_rec is None or remaining:
            parser.error('--integration requires --config and --lidar-rec')
        check_contract(args.integration / 'full-no-thin' / 'trace.bin', args.config)
        check_bl017(args.integration / 'bl017-full' / 'trace.bin',
                    args.integration / 'bl017-divergence' / 'trace.bin', args.lidar_rec)
        check_initialization_with_zero_voxels(args.integration / 'bl017-initialization' / 'trace.bin')
