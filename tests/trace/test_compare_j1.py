"""Exercise J1 with complete records and changes confined to one field or call."""
import argparse
import io
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest

import compare_trace
import trace_format as tf
from test_compare_trace import processing_frame, replace_field, wire
from test_trace_format import string


# Offsets from trace-format.md §4.3. These are independent of the comparator.
QUEUE = ('imu_last', 'imu_next', 'imu_deque_front', 'imu_deque_count')


def field_offsets(stage, kind, payload):
    def queue(start):
        return [(start + 4 * i, name) for i, name in enumerate(QUEUE)]

    if stage == 1:
        fields = [(0, 'rec'), (4, 'type'), (5, 'result')]
        if payload[4:6] == b'\0\0':
            fields += [(6, 'sec'), (10, 'nsec')]
        return fields
    if stage == 2:
        fields = [(0, 'lidar_rec'), (4, 'trigger_rec'), (8, 'lidar_beg_time'),
                  (16, 'lidar_end_time'), (24, 'imu_need_init'), (25, 'first_frame')]
        added = 26
        if payload[25]:
            fields += [(26, 'G_m_s2'), (34, 'gravity_x'), (42, 'gravity_y'), (50, 'gravity_z')]
            added = 58
        fields.append((added, 'added'))
        front = added + 4
        if struct.unpack_from('<I', payload, added)[0]:
            fields.append((front, 'added_first'))
            front += 4
        return fields + queue(front)
    if (stage, kind) == (4, 2):
        count, = struct.unpack_from('<I', payload)
        groups_at = 4 + 20 * count
        groups, = struct.unpack_from('<I', payload, groups_at)
        return [(0, 'point_count'), (groups_at, 'time_seq_count')] + (
            [(groups_at + 4, 'time_seq')] if groups else [])
    if (stage, kind) == (13, 1):
        start = 7221 if payload[20] else 21
        return [(0, 's7'), (start, 'idx'), (start + 4, 'k'), (start + 8, 'point_count')]
    if (stage, kind) == (15, 1):
        return [(0, 'called'), (1, 'point_count')] if payload[0] else [(0, 'called')]
    return {
        (3, 2): [(4, 'point_count')],
        (8, 1): [(0, 'is_first_frame'), (1, 'idx'), (5, 'k'), (9, 'time_current'),
                 (17, 'time_predict_last_const'), (25, 'time_update_last')] + queue(33),
        (8, 2): queue(0) + [(16, 'time_predict_last_const'), (24, 'time_update_last')],
        (9, 1): [(16, 'time_predict_last_const'), (24, 'imu_rec'), (28, 'imu_time')],
        (9, 2): [(0, 'dt'), (8, 'time_predict_last_const')],
        (10, 1): [(7216, 'imu_rec'), (7220, 'imu_time'), (7228, 'time_update_last')],
        (10, 2): [(0, 'dt_cov'), (8, 'time_update_last')],
        (12, 1): [(16, 'time_predict_last_const'), (24, 'time_current')] + queue(32),
        (12, 2): [(0, 'dt'), (8, 'time_predict_last_const')],
        (14, 3): [(8, 'lidar_end_time'), (16, 'sec'), (20, 'nsec')],
    }.get((stage, kind), [])


def change_field(stage, kind, payload, offset, name):
    changed = bytearray(payload)
    changed[offset] ^= 1
    if stage == 1 and name in ('type', 'result'):
        return (bytes(changed[:6]).ljust(62, b'\0') if changed[4:6] == b'\0\0'
                else bytes(changed[:6]))
    if stage == 2 and name == 'first_frame':
        return changed[:26] + (bytes(32) + changed[26:] if changed[25] else changed[58:])
    if stage == 2 and name == 'added':
        if not struct.unpack_from('<I', payload, offset)[0]:
            changed[offset + 4:offset + 4] = bytes(4)
        elif not struct.unpack_from('<I', changed, offset)[0]:
            del changed[offset + 4:offset + 8]
    if (stage, kind) == (4, 2) and name in ('point_count', 'time_seq_count'):
        item_size = 20 if name == 'point_count' else 4
        if changed[offset] > payload[offset]:
            changed[offset + 4:offset + 4] = bytes(item_size)
        else:
            del changed[offset + 4:offset + 4 + item_size]
    if (stage, kind) == (15, 1) and name == 'called':
        return b'\0' if not changed[0] else b'\1' + bytes(20)
    return changed


def field_cases(records):
    seen = set()
    for stage, kind, frame, group, payload in records:
        fields = tuple(field_offsets(stage, kind, payload))
        for offset, name in fields:
            key = stage, kind, fields, offset
            if key in seen:
                continue
            seen.add(key)
            original = stage, kind, frame, group, payload
            changed = stage, kind, frame, group, change_field(stage, kind, payload, offset, name)
            yield original, changed, name


def check_record_field(test, original, changed, name):
    stage, kind = original[:2]
    location = f'call=0 {tf.STAGE_NAMES[stage]} {tf.KIND_NAMES[kind]}'
    with test.subTest(location=location, field=name):
        with test.assertRaisesRegex(ValueError, rf'{location} .* {name} differs$'):
            compare_trace.check_j1(io.BytesIO(wire([original])), io.BytesIO(wire([changed])))


class J1Tests(unittest.TestCase):
    def setUp(self):
        self.records = processing_frame()

    def compare(self, candidate, reference=None):
        if reference is None:
            reference = self.records
        return compare_trace.check_j1(io.BytesIO(wire(reference)), io.BytesIO(wire(candidate)))

    def test_cli_accepts_equal_full_traces(self):
        with tempfile.TemporaryDirectory() as directory:
            trace = Path(directory) / 'trace.bin'
            trace.write_bytes(wire(self.records))
            cli = Path(compare_trace.__file__)
            result = subprocess.run([sys.executable, '-B', cli, 'j1', trace, trace],
                                    capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn('"mismatches": 0', result.stdout)

    def test_only_j1_fields_are_compared(self):
        changed = self.records.copy()
        replace_field(changed, 0, 14, 'd', 99.0)  # Angular velocity
        replace_field(changed, 30, 24, 'd', 99.0)  # S9 position
        self.assertEqual(self.compare(changed)['records'], len(changed))

    def test_each_j1_field_and_conditional_layout(self):
        # S1b's first-frame values and added-IMU identifier are independent options.
        first = self.records[3]
        later = self.records[15]
        first_without_added = (*first[:4], first[4][:58] + bytes(4) + first[4][66:])
        later_with_added = (*later[:4], later[4][:26] + struct.pack('<II', 1, 2) + later[4][30:])
        s7 = self.records[28]
        s7_without_cov = (*s7[:4], s7[4][:20] + b'\0' + s7[4][7221:])
        not_called = (*self.records[31][:4], b'\0')
        cases = list(field_cases(self.records + [first_without_added, later_with_added,
                                                s7_without_cov, not_called]))
        self.assertGreaterEqual(len(cases), 100)
        for original, changed, name in cases:
            check_record_field(self, original, changed, name)

    def test_conditional_covariance_does_not_move_j1_fields(self):
        changed = self.records.copy()
        stage, kind, frame, group, payload = changed[28]
        changed[28] = stage, kind, frame, group, payload[:20] + b'\0' + payload[7221:]
        self.assertEqual(self.compare(changed)['odometry'], 1)
        replace_field(changed, 28, 21, 'i', 0)
        with self.assertRaisesRegex(ValueError, r'call=28 S7 IN.*idx differs'):
            self.compare(changed)

    def test_stage_specific_counts_and_event_flags(self):
        for call, offset, fmt, value, field in (
            (2, 5, 'B', 2, 'result'),
            (13, 4, 'I', 4, 'point_count'),
            (17, 108, 'I', 4, 'time_seq'),
            (31, 1, 'I', 6, 'point_count'),
            (31, 0, 'B', 0, 'called'),
        ):
            with self.subTest(field=field, call=call):
                changed = self.records.copy()
                replace_field(changed, call, offset, fmt, value)
                with self.assertRaisesRegex(ValueError, rf'call={call} .*{field} differs'):
                    self.compare(changed)

    def test_same_type_swaps_report_the_first_named_field(self):
        # The fixture has independent, distinct values for input/output times,
        # queue fields and sensor stamps. Swapping adjacent fields must be seen.
        for call, first, second, fmt, field in (
            (3, 8, 16, 'd', 'lidar_beg_time'),
            (19, 16, 24, 'd', 'time_predict_last_const'),
            (22, 7220, 7228, 'd', 'imu_time'),
            (26, 16, 24, 'd', 'time_predict_last_const'),
            (30, 16, 20, 'I', 'sec'),
        ):
            with self.subTest(call=call):
                changed = self.records.copy()
                payload = self.records[call][-1]
                a, = struct.unpack_from('<' + fmt, payload, first)
                b, = struct.unpack_from('<' + fmt, payload, second)
                self.assertNotEqual(a, b)
                replace_field(changed, call, first, fmt, b)
                replace_field(changed, call, second, fmt, a)
                with self.assertRaisesRegex(ValueError, rf'call={call} .*{field}'):
                    self.compare(changed)

    def test_first_call_wins_over_later_damage(self):
        changed = self.records.copy()
        changed[20:24] = changed[22:24] + changed[20:22]
        with self.assertRaisesRegex(ValueError, r'call=20 S4i IN.*S5 IN'):
            compare_trace.check_j1(io.BytesIO(wire(self.records)), io.BytesIO(wire(changed)[:-3]))

    def test_signed_zero_and_equal_nan_bits(self):
        changed = self.records.copy()
        replace_field(changed, 18, 17, 'd', -0.0)
        with self.assertRaisesRegex(ValueError, r'call=18 S0 IN.*time_predict_last_const'):
            self.compare(changed)
        replace_field(changed, 18, 17, 'Q', 0x7ff8000000000000)
        with self.assertRaisesRegex(ValueError, r'call=18 S0 IN.*NaN'):
            self.compare(changed, changed)

    def test_record_removed_at_end(self):
        with self.assertRaisesRegex(ValueError, r'call=32 S8 OUT.*terminal'):
            self.compare(self.records[:-1])

    def test_comparison_requires_matching_run_inputs_and_normal_full_traces(self):
        reference = wire(self.records)
        candidate = bytearray(reference)
        candidate[13] = 1  # C writer has a different build and toolchain.
        candidate = candidate.replace(string('V0'), string('release'), 1)
        candidate = candidate.replace(string('g++ test'), string('rustc test'), 1)
        self.assertEqual(compare_trace.check_j1(io.BytesIO(reference), io.BytesIO(candidate))['mismatches'], 0)
        for offset, value, diagnostic in (
            (12, 1, 'two full traces'),
            (len(candidate) - 5, 1, r'call=33 terminal: invalid or abnormal candidate termination'),
        ):
            with self.subTest(offset=offset):
                changed = bytearray(candidate)
                changed[offset] = value
                with self.assertRaisesRegex(ValueError, diagnostic):
                    compare_trace.check_j1(io.BytesIO(reference), io.BytesIO(changed))
        changed = candidate.replace(b'\xdd' * 32, b'\x11' * 32, 1)
        with self.assertRaisesRegex(ValueError, 'input_sha256 differs'):
            compare_trace.check_j1(io.BytesIO(reference), io.BytesIO(changed))


def check_recorded_fields(path):
    records = []
    seen = set()
    representative = {(2, 3): (8, 'lidar_beg_time'), (9, 2): (0, 'dt'),
                      (14, 3): (8, 'lidar_end_time')}
    full_trace_cases = {}
    with path.open('rb') as stream:
        tf.read_header(stream)
        while True:
            stage, kind, call, frame, group, length = struct.unpack('<BBIIII', tf.exact(stream, 18))
            start = stream.tell()
            payload = tf.exact(stream, length)
            if stage == 255:
                break
            if (stage, kind) in representative:
                offset, name = representative[stage, kind]
                full_trace_cases.setdefault((stage, kind), (call, start + offset, name))
            offsets = tuple(field_offsets(stage, kind, payload))
            key = stage, kind, offsets
            if offsets and key not in seen:
                seen.add(key)
                records.append((stage, kind, frame, group, payload))
    test = unittest.TestCase()
    cases = list(field_cases(records))
    test.assertGreaterEqual(len(cases), 70)
    for original, changed, name in cases:
        check_record_field(test, original, changed, name)
    test.assertEqual(full_trace_cases.keys(), representative.keys())
    trace = path.read_bytes()
    test.assertEqual(compare_trace.check_j1(io.BytesIO(trace), io.BytesIO(trace))['mismatches'], 0)
    changed = bytearray(trace)
    for (stage, kind), (call, offset, name) in full_trace_cases.items():
        location = f'call={call} {tf.STAGE_NAMES[stage]} {tf.KIND_NAMES[kind]}'
        changed[offset] ^= 1
        with test.assertRaisesRegex(ValueError, rf'{location} .* {name} differs$'):
            compare_trace.check_j1(io.BytesIO(trace), io.BytesIO(changed))
        changed[offset] ^= 1
    print(f'J1 contract: {len(cases)} individual field changes in recorded payloads')
    print(f'J1 contract: {len(full_trace_cases)} field changes at original calls in the full synthetic trace')


if __name__ == '__main__':
    if sys.argv[1:2] == ['--trace']:
        parser = argparse.ArgumentParser(description=__doc__)
        parser.add_argument('--trace', required=True, type=Path, help='full trace from the small synthetic input')
        check_recorded_fields(parser.parse_args().trace)
    else:
        unittest.main()
