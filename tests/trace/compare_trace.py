"""Compare J1 calls, check J2 links, or inspect J5 in PLTRACE v6 traces."""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import struct
import sys

from check_trace_sources import initial_state_fields
import trace_format as tf


PL_SIZE = struct.calcsize('<5f')
STATE_SIZE = struct.calcsize('<42d')
COV_SIZE = struct.calcsize('<900d')
EMPTY_HASH = tf.xxhash64(b'')
STATE_FIELDS = ('pos', 'rot', 'offset_R_L_I', 'offset_T_L_I', 'vel', 'omg',
                'acc', 'gravity', 'bg', 'ba')


RECORD_HEADER = struct.Struct('<BBIIII')
UINT32 = struct.Struct('<I')
FLOAT64 = struct.Struct('<d')
QUEUE_FIELDS = 'I:imu_last I:imu_next I:imu_deque_front I:imu_deque_count'


def j1_layout(offset, fields):
    """The contiguous J1 fields of a v6 payload, in wire order."""
    start = offset
    names = []
    floating = []
    for field in fields.split():
        fmt, name = field.split(':')
        size = struct.calcsize('<' + fmt)
        names.append((offset - start, size, name))
        if fmt == 'd':
            floating.append(offset - start)
        offset += size
    return start, offset, tuple(names), tuple(floating)


J1_LAYOUTS = {
    (3, 2): j1_layout(4, 'I:point_count'),
    (8, 1): j1_layout(0, 'B:is_first_frame i:idx i:k d:time_current '
                        'd:time_predict_last_const d:time_update_last ' + QUEUE_FIELDS),
    (8, 2): j1_layout(0, QUEUE_FIELDS + ' d:time_predict_last_const d:time_update_last'),
    (9, 1): j1_layout(16, 'd:time_predict_last_const I:imu_rec d:imu_time'),
    (9, 2): j1_layout(0, 'd:dt d:time_predict_last_const'),
    (10, 1): j1_layout(16 + COV_SIZE, 'I:imu_rec d:imu_time d:time_update_last'),
    (10, 2): j1_layout(0, 'd:dt_cov d:time_update_last'),
    (12, 1): j1_layout(16, 'd:time_predict_last_const d:time_current ' + QUEUE_FIELDS),
    (12, 2): j1_layout(0, 'd:dt d:time_predict_last_const'),
    (14, 3): j1_layout(8, 'd:lidar_end_time I:sec I:nsec'),
}
S1A_LAYOUTS = tuple(j1_layout(0, 'I:rec B:type B:result' + tail)
                    for tail in ('', ' I:sec I:nsec'))
S1B_LAYOUTS = {
    (first, added): j1_layout(0, 'I:lidar_rec I:trigger_rec d:lidar_beg_time d:lidar_end_time '
                               'B:imu_need_init B:first_frame' +
                               (' d:G_m_s2 d:gravity_x d:gravity_y d:gravity_z' if first else '') +
                               ' I:added' + (' I:added_first' if added else '') + ' ' + QUEUE_FIELDS)
    for first in (0, 1) for added in (False, True)
}
S2B_COUNT = j1_layout(0, 'I:point_count')
S7_SEQUENCE = j1_layout(0, 'I:s7')
S7_LAYOUTS = tuple(j1_layout(offset, 'i:idx i:k I:point_count') for offset in (21, 21 + COV_SIZE))
S8_LAYOUTS = tuple(j1_layout(0, fields) for fields in ('B:called', 'B:called I:point_count'))


def j1_sections(stage, kind, payload):
    key = (stage, kind)
    layout = J1_LAYOUTS.get(key)
    if layout is not None:
        return (layout,)
    if stage == 1:
        return (S1A_LAYOUTS[payload[4:6] == b'\0\0'],)
    if stage == 2:
        first = payload[25]
        if first not in (0, 1):
            raise ValueError('invalid S1b first-frame flag')
        added, = UINT32.unpack_from(payload, 26 + first * 32)
        return (S1B_LAYOUTS[first, added != 0],)
    if key == (4, 2):
        points, = UINT32.unpack_from(payload)
        start = 4 + PL_SIZE * points
        groups, = UINT32.unpack_from(payload, start)
        return S2B_COUNT, (start, start + 4 * (1 + groups), ((0, 4, 'time_seq_count'),), ())
    if key == (13, 1):
        present = payload[20]
        if present not in (0, 1):
            raise ValueError('invalid S7 covariance flag')
        return S7_SEQUENCE, S7_LAYOUTS[present]
    if key == (15, 1):
        called = payload[0]
        if called not in (0, 1):
            raise ValueError('invalid S8 called flag')
        return (S8_LAYOUTS[called],)
    return ()


def j1_record(stream, call, side):
    try:
        stage, kind, number, frame, group, length = RECORD_HEADER.unpack(tf.exact(stream, RECORD_HEADER.size))
        if number != call or number == tf.NONE:
            raise ValueError(f'expected contiguous call {call}, got {number}')
        kinds = (3,) if stage in (1, 2, 14, 255) else (2,) if stage == 3 else (1, 2)
        if (stage != 255 and not 1 <= stage <= 15) or kind not in kinds:
            raise ValueError('invalid record stage/kind')
        if stage == 255 and (frame, group, length) != (tf.NONE, tf.NONE, 5):
            raise ValueError('invalid terminal framing')
        return (stage, kind, frame, group), tf.exact(stream, length)
    except ValueError as exc:
        raise ValueError(f'call={call} {side}: {exc}') from exc


def j1_location(identity, call):
    stage, kind, frame, group = identity
    if stage == 255:
        return f'call={call} terminal'
    return tf.record_location(stage, kind, call, frame, group)


def j1_projection(record, call):
    identity, payload = record
    try:
        sections = j1_sections(*identity[:2], payload)
        fields = []
        for start, end, names, floating in sections:
            if end > len(payload):
                raise ValueError('truncated J1 fields')
            data = payload[start:end]
            for offset in floating:
                if math.isnan(FLOAT64.unpack_from(data, offset)[0]):
                    name = next(name for at, _, name in names if offset == at)
                    raise ValueError(f'{name}: NaN in J1 field')
            fields.append(data)
        return sections, fields
    except (ValueError, IndexError, struct.error) as exc:
        raise ValueError(f'{j1_location(identity, call)}: {exc}') from exc


def check_j1(reference, candidate):
    """Compare complete self-running traces one call at a time."""
    expected = tf.read_header(reference)
    actual = tf.read_header(candidate)
    if expected['mode'] or actual['mode']:
        raise ValueError('J1 requires two full traces')
    for field in ('input_sha256', 'config_sha256', 'threads'):
        if expected[field] != actual[field]:
            raise ValueError(f'{field} differs between trace headers')
    call = odometry = 0
    while True:
        left = j1_record(reference, call, 'reference')
        right = j1_record(candidate, call, 'candidate')
        identity = left[0]
        if identity != right[0]:
            raise ValueError(f'{j1_location(identity, call)}: candidate has {j1_location(right[0], call)}')
        if identity[0] == 255:
            for side, stream, payload in (('reference', reference, left[1]), ('candidate', candidate, right[1])):
                reason, count = struct.unpack('<BI', payload)
                if reason != 0 or count != call or stream.read(1):
                    raise ValueError(f'call={call} terminal: invalid or abnormal {side} termination '
                                     f'(reason={reason}, count={count})')
            return dict(records=call, odometry=odometry, mismatches=0)
        layouts, fields = j1_projection(left, call)
        _, other = j1_projection(right, call) if left[1] != right[1] else (layouts, fields)
        if fields != other:
            for (_, _, names, _), first, second in zip(layouts, fields, other):
                if first == second:
                    continue
                name = next((name for offset, size, name in names
                             if first[offset:offset + size] != second[offset:offset + size]), 'time_seq')
                raise ValueError(f'{j1_location(identity, call)}: {name} differs')
        odometry += identity[0] == 14
        call += 1


def same(actual, expected, link):
    if actual != expected:
        raise ValueError(link)


def queue(data):
    return data['last'], data['next'], data['front'], data['count']


def f64(value):
    return struct.pack('<d', value)


def initial_cov_hash():
    # reset_cov_output in src/parameters.cpp, in canonical row order.
    values = [0.0] * 900
    values[::31] = [0.01] * 21 + [0.0001] * 3 + [0.001] * 6
    return tf.xxhash64(struct.pack('<900d', *values))


def distribution(histogram):
    """Return nearest-rank percentiles for the processed frames."""
    count = sum(histogram.values())
    if not count:
        return {}
    result = {}
    bins = sorted(histogram.items())
    for name, percent in [('min', 0), ('p50', 50), ('p95', 95), ('max', 100)]:
        rank = max(1, (count * percent + 99) // 100)
        for value, frequency in bins:
            rank -= frequency
            if rank <= 0:
                result[name] = value
                break
    return result


class J2:
    def __init__(self, config):
        self.config = config
        self.imu = {}
        self.imu_order = []
        self.init_imu_count = 0
        self.lidar = {}
        self.gravity_norm = None
        self.mean_acc = None
        self.next_group_queue = None
        self.group_entry_queue = None
        self.frame_points = b''
        self.downsampled = b''
        self.group_sizes = []
        self.groups_in_frame = 0
        self.points_in_frame = 0
        self.world = bytearray()
        self.neighbors = bytearray()
        self.initialized = False
        self.attitude_state = None
        self.state_hash = self.cov_hash = self.map_hash = None
        self.predict_last = self.update_last = f64(0.0)
        self.group_time = None
        self.active_imu = None
        self.s7_index = 0
        self.frames = self.groups = self.cov_updates = self.selected = 0
        self.groups_per_frame = Counter()
        self.points_per_frame = Counter()
        self.categories = Counter()
        self.selected_by_category = Counter()
        self.sample_reasons = Counter()

    def header(self, header):
        same(header['mode'], 0, 'J2 requires a full trace')
        same(header['config_sha256'], hashlib.sha256(self.config.read_bytes()).hexdigest(),
             'configuration SHA256 differs from trace header')
        fields = initial_state_fields(self.config)
        self.initial_state = b''.join(fields[name] for name in STATE_FIELDS)
        self.initial_cov = initial_cov_hash()
        self.interval = header['interval']
        self.first = header['first']

    def record(self, stage, kind, call, frame, group, raw, data):
        try:
            if stage <= 7:
                self.initialization(stage, kind, raw, data)
            elif stage == 8:
                self.group_start(kind, data)
            elif stage <= 13:
                if kind == 1:
                    self.group_input(stage, group, raw, data)
                else:
                    self.group_output(stage, group, data)
            elif stage == 14:
                same(data['state_hash'], self.state_hash, 'state hash differs from last S4-S7 OUT')
                self.groups_per_frame[self.groups_in_frame] += 1
                self.points_per_frame[self.points_in_frame] += 1
            elif kind == 1 and data['called']:
                same(data['points_hash'], tf.xxhash64(self.world), 'world points hash differs from S7 OUT')
                same(data['near_hash'], tf.xxhash64(self.neighbors), 'neighbors hash differs from S7 OUT')
            elif kind == 2:
                if not data['indices'] and not data['evicted']:
                    same(data['hash'], self.map_hash, 'map hash changed without insertions or evictions')
                self.map_hash = data['hash']
        except ValueError as exc:
            location = tf.record_location(stage, kind, call, frame, group)
            raise ValueError(f'{location}: {exc}') from exc

    def initialization(self, stage, kind, raw, data):
        if stage == 1 and data['type'] == 0 and data['result'] == 0:
            rec = data['rec']
            self.imu_order.append(rec)
            time = data['sec'] + 1e-9 * data['nsec']
            self.imu[rec] = f64(time), raw[14:62]
        elif stage == 3 and data['n']:
            self.lidar[data['rec']] = raw[8:8 + PL_SIZE * data['n']]
        elif stage == 2:
            self.frame_points = self.lidar.pop(data['lidar_rec'])
            self.initialized = not data['need_init']
            self.next_group_queue = queue(data)
            self.frames += 1
            self.groups_in_frame = 0
            self.world.clear()
            self.neighbors.clear()
            if data['first']:
                self.gravity_norm = raw[26:34]
                same(raw[34:58], self.initial_state[264:288], 'gravity differs from configuration')
            if data['added']:
                end = self.init_imu_count + data['added']
                added = self.imu_order[self.init_imu_count:end]
                same((len(added), added[0] if added else tf.NONE),
                     (data['added'], data['added_first']), 'added IMU range differs from accepted S1a IMU prefix')
                self.init_imu_count = end
        elif stage == 5:
            if kind == 1:
                same(data['recs'], self.imu_order[:self.init_imu_count],
                     'IMU recs differ from accumulated S1b OUT additions')
            else:
                self.mean_acc = raw[:24]
                self.initialized = not data['need_init']
        elif stage == 4:
            if kind == 1:
                points = self.frame_points if self.initialized else b''
                same(data['n'], len(points) // PL_SIZE, 'point count differs from S2a OUT / empty input')
                same(data['hash'], tf.xxhash64(points) if points else EMPTY_HASH,
                     'points hash differs from S2a OUT / empty input')
            else:
                self.points_in_frame = data['n']
                self.downsampled = raw[4:4 + PL_SIZE * data['n']]
                self.group_sizes = data['times']
        elif stage == 6:
            if kind == 1:
                same(raw[:24], self.mean_acc, 'mean_acc differs from S3a OUT')
                same(raw[24:32], self.gravity_norm, 'gravity norm differs from first S1b EV')
                same(raw[32:368], self.initial_state, 'state differs from initial state / S1b gravity')
                same(data['cov_hash'], self.initial_cov, 'covariance hash differs from P_init_output')
            else:
                cov_start = 1 + STATE_SIZE
                self.attitude_state = raw[1:cov_start]
                self.state_hash = tf.xxhash64(self.attitude_state)
                self.cov_hash = tf.xxhash64(raw[cov_start:cov_start + COV_SIZE])
                same(self.cov_hash, self.initial_cov, 'covariance differs from P_init_output')
        elif stage == 7:
            if kind == 1:
                same(raw[:STATE_SIZE], self.attitude_state, 'state differs from S3b OUT')
                same(raw[STATE_SIZE + 4:-4], self.frame_points, 'points differ from S2a OUT')
            elif data['created']:
                self.map_hash = data['hash']

    def group_start(self, kind, data):
        predict_last = f64(data['predict_last'])
        update_last = f64(data['update_last'])
        if kind == 1:
            same(queue(data), self.next_group_queue, 'IMU queue differs from S1b EV / preceding S4g IN')
            same((predict_last, update_last), (self.predict_last, self.update_last),
                 'prediction/update times differ from prior group or initial values')
            self.group_time = f64(data['current'])
        else:
            self.predict_last, self.update_last = predict_last, update_last
            self.group_entry_queue = queue(data)
            self.active_imu = None

    def group_input(self, stage, group, raw, data):
        same(data['state_hash'], self.state_hash, 'state hash differs from preceding OUT')
        same(data['cov_hash'], self.cov_hash, 'covariance hash differs from preceding OUT')
        if stage in (9, 12):
            same(f64(data['predict_last']), self.predict_last, 'prediction time differs from S0 / S4 OUT')
        if stage in (9, 10):
            rec = data['imu_rec']
            if rec not in self.imu:
                raise ValueError('IMU rec is absent from accepted S1a IMU records')
            same(f64(data['imu_time']), self.imu[rec][0], 'IMU time differs from S1a EV')
            if stage == 9:
                if self.active_imu is None:
                    same(rec, self.group_entry_queue[1], 'IMU rec differs from S0 OUT imu_next')
                self.active_imu = rec
            else:
                same(rec, self.active_imu, 'IMU rec differs from preceding S4i IN')
                same(f64(data['update_last']), self.update_last, 'update time differs from S0 / S5 OUT')
        elif stage == 11:
            same(raw[16:64], self.imu[self.active_imu][1], 'IMU angular/acceleration differ from S1a EV')
        elif stage == 12:
            same(f64(data['current']), self.group_time, 'current time differs from S0 IN')
            self.next_group_queue = queue(data)
            # The queue advances only after an S4i; later queue transitions are J1.
            if self.active_imu is None:
                same(self.next_group_queue, self.group_entry_queue, 'IMU queue differs from S0 OUT')
        elif stage == 13:
            self.s7_index = data['s7']
            start = PL_SIZE * (data['idx'] + 1)
            end = start + PL_SIZE * self.group_sizes[group]
            same(data['points_hash'], tf.xxhash64(self.downsampled[start:end]),
                 'group points hash differs from S2b OUT')
            if data['first']:
                same(data['map_hash'], self.map_hash, 'map hash differs from last S3c / S8 OUT')

    def group_output(self, stage, group, data):
        self.state_hash = data['state_hash']
        self.cov_hash = data['cov_hash']
        if stage in (9, 12):
            self.predict_last = f64(data['predict_last'])
        elif stage == 10:
            self.update_last = f64(data['update_last'])
            self.cov_updates += 1
        elif stage == 13:
            self.groups += 1
            self.groups_in_frame += 1
            self.world.extend(data['pw_bytes'])
            for point in data['details']:
                ids = point['near']
                self.neighbors.extend(struct.pack(f'<B{len(ids)}I', len(ids), *ids))
            self.count_sample(group, data)

    def count_sample(self, group, data):
        category = (('at_least_30' if data['branch'] == 1 else 'under_30') if data['valid']
                    else f'failure_{tf.s7_failure(data["details"])}')
        early = self.categories[category] < self.first
        self.categories[category] += 1
        if data['selected']:
            self.selected += 1
            self.selected_by_category[category] += 1
            reasons = []
            if group in (0, len(self.group_sizes) - 1):
                reasons.append('frame_edge')
            if self.s7_index % self.interval == 0:
                reasons.append('interval')
            if early:
                reasons.append('first_in_category')
            self.sample_reasons['+'.join(reasons)] += 1

    def report(self, records):
        return dict(records=records, frames=self.frames,
                    processed_frames=sum(self.groups_per_frame.values()), groups=self.groups,
                    groups_per_frame=distribution(self.groups_per_frame),
                    points_per_frame=distribution(self.points_per_frame),
                    dt_cov_positive=self.cov_updates, selected_s7=self.selected,
                    interval=self.interval, first=self.first,
                    selected_s7_by_category=dict(self.selected_by_category),
                    s7_categories=dict(self.categories), sample_reasons=dict(self.sample_reasons))


def check_j2(stream, config):
    comparator = J2(Path(config))
    _, count, reason = tf.check(stream, on_header=comparator.header, on_record=comparator.record)
    same(reason, 0, f'trace ended abnormally (reason={reason})')
    if not comparator.frames:
        raise ValueError('trace has no synchronized frames')
    return comparator.report(count)


def check_j5(stream):
    """Count nonfinite flags and classify the end of a full or divergence trace."""
    result = dict(records_checked=0, nonfinite_records=0, state_nonfinite_records=0,
                  covariance_nonfinite_records=0, first_nonfinite=None,
                  terminal_reason=None, trace_error=None)

    def record(stage, kind, call, frame, group, payload, data):
        result['records_checked'] += 1
        state_bad = data.get('state_bad', False)
        cov_bad = data.get('cov_bad', False)
        if state_bad or cov_bad:
            result['nonfinite_records'] += 1
            result['state_nonfinite_records'] += state_bad
            result['covariance_nonfinite_records'] += cov_bad
            if result['first_nonfinite'] is None:
                result['first_nonfinite'] = dict(stage=tf.STAGE_NAMES[stage], call=call,
                                                 frame=frame, group=None if group == tf.NONE else group)

    try:
        _, _, result['terminal_reason'] = tf.check(stream, on_record=record, verify_bl017=True)
    except ValueError as exc:
        result['trace_error'] = str(exc)
    result['abnormal_end'] = result['terminal_reason'] != 0
    result['diverged'] = result['abnormal_end'] or result['nonfinite_records'] > 0
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__, epilog=(
        'For a normal J1 verdict, first run trace_format.py check on both full traces. '
        'J1 compares selected fields in call order.'))
    parser.add_argument('command', choices=['j1', 'j2', 'j5'])
    parser.add_argument('trace', type=Path)
    parser.add_argument('candidate', type=Path, nargs='?', help='candidate trace for J1')
    parser.add_argument('--config', type=Path, help='YAML used to record the trace (required for J2)')
    args = parser.parse_args()
    if args.command == 'j2' and args.config is None:
        parser.error('j2 requires --config')
    if (args.command == 'j1') != (args.candidate is not None):
        parser.error('only j1 requires a candidate trace')
    try:
        with args.trace.open('rb') as stream:
            if args.command == 'j1':
                with args.candidate.open('rb') as candidate:
                    result = check_j1(stream, candidate)
                result['candidate_bytes'] = args.candidate.stat().st_size
            elif args.command == 'j2':
                result = check_j2(stream, args.config)
                result['mismatches'] = 0
            else:
                result = check_j5(stream)
        result['trace_bytes'] = args.trace.stat().st_size
        print(json.dumps(result, sort_keys=True))
    except (ValueError, OSError) as exc:
        print(f'{args.command.upper()}: {exc}', file=sys.stderr)
        return 1
    return int(result.get('diverged', False))


if __name__ == '__main__':
    sys.exit(main())
