"""Compare J1/J3/J4 calls, check J2 links, or inspect J5 in PLTRACE v6 traces."""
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


def slice_bytes(payload, start, end, field_name):
    """Return payload[start:end] after verifying slice bounds."""
    if start < 0 or end < start or end > len(payload):
        raise ValueError(f'{field_name}: truncated payload ({len(payload)} < {end})')
    return payload[start:end]


def j3_s7_discrete_points(payload, point_count):
    """Extract only J3 fields from S7 OUT point details, excluding all exception floats."""
    offset = 7
    points = []
    for _ in range(point_count):
        slice_bytes(payload, offset, offset + 13, 'point_details')
        offset += 12  # skip PQ (exception)
        near_count = payload[offset]
        if near_count > 5:
            raise ValueError('invalid S7 neighbor count')
        near_bytes = slice_bytes(payload, offset, offset + 1 + 4 * near_count, 'point_details')
        offset += 1 + 4 * near_count
        slice_bytes(payload, offset, offset + 8 * near_count + 1, 'point_details')
        offset += 8 * near_count  # skip neighbor distances (exception)
        has_next = payload[offset]
        offset += 1 + (8 if has_next else 0)  # skip next_distance (exception)
        slice_bytes(payload, offset, offset + 1, 'point_details')
        has_outside = payload[offset]
        offset += 1 + (8 if has_outside else 0)  # skip outside_distance (exception)
        slice_bytes(payload, offset, offset + 1, 'point_details')
        fitted = payload[offset]
        offset += 1
        plane = None
        if fitted:
            slice_bytes(payload, offset, offset + 1, 'point_details')
            plane = payload[offset]
            step = 1 + 16 + 4 + (4 if plane else 0)  # skip pabcd, residual, pd2 (exception)
            slice_bytes(payload, offset, offset + step, 'point_details')
            offset += step
        slice_bytes(payload, offset, offset + 1, 'point_details')
        accepted = payload[offset]
        offset += 1
        points.append((near_bytes, has_next, has_outside, fitted, plane, accepted))
    return tuple(points), offset


def j3_fields(stage, kind, payload, pending_n):
    """Return ordered (field_name, comparable_value) pairs for J3 outputs (spec §4.3)."""
    if kind != 2:
        return ()
    if stage == 3:  # S2a OUT
        n, = UINT32.unpack_from(slice_bytes(payload, 0, 8, 'point_count'), 4)
        curvatures = b''.join(slice_bytes(payload, 8 + i * 20 + 16, 8 + (i + 1) * 20, 'curvature') for i in range(n))
        src_start = 8 + 20 * n
        return (
            ('point_count', n),
            ('curvature', curvatures),
            ('source_indices', slice_bytes(payload, src_start, src_start + 4 * n, 'source_indices')),
        )
    if stage == 4:  # S2b OUT
        n_out, = UINT32.unpack_from(slice_bytes(payload, 0, 4, 'point_count'), 0)
        curvatures = b''.join(slice_bytes(payload, 4 + i * 20 + 16, 4 + (i + 1) * 20, 'curvature') for i in range(n_out))
        seq_start = 4 + 20 * n_out
        groups, = UINT32.unpack_from(slice_bytes(payload, seq_start, seq_start + 4, 'time_seq'), 0)
        seq_end = seq_start + 4 * (1 + groups)
        return (
            ('point_count', n_out),
            ('curvature', curvatures),
            ('time_seq', slice_bytes(payload, seq_start, seq_end, 'time_seq')),
            ('voxel_assignment', slice_bytes(payload, seq_end, len(payload), 'voxel_assignment')),
        )
    if stage == 5:  # S3a OUT: mean_acc(24)+mean_gyr(24)+b_first(1)+N(4)+need_init(1)
        return (
            ('N', slice_bytes(payload, 49, 53, 'N')),
            ('imu_need_init', slice_bytes(payload, 53, 54, 'imu_need_init')),
        )
    if stage == 6:  # S3b OUT: branch(1)+...
        return (('branch', slice_bytes(payload, 0, 1, 'branch')),)
    if stage == 7:  # S3c OUT: n*PW + created(1) + [first_pid(4)+count(4)+ev_n(4)+ev_n*16+hash(8)]
        if pending_n is None:
            raise ValueError('S3c OUT without IN')
        off = 16 * pending_n
        created = slice_bytes(payload, off, off + 1, 'created')[0]
        if not created:
            return (('created', created),)
        ev_count, = UINT32.unpack_from(slice_bytes(payload, off + 9, off + 13, 'evicted_cells'), 0)
        ev_end = off + 13 + 16 * ev_count
        return (
            ('created', created),
            ('first_pid', slice_bytes(payload, off + 1, off + 5, 'first_pid')),
            ('inserted_count', slice_bytes(payload, off + 5, off + 9, 'inserted_count')),
            ('evicted_cells', slice_bytes(payload, off + 9, ev_end, 'evicted_cells')),
            ('map_hash', slice_bytes(payload, ev_end, ev_end + 8, 'map_hash')),
        )
    if stage == 11:  # S6 OUT: satu_check(6) + ...
        return (('satu_check', slice_bytes(payload, 0, 6, 'satu_check')),)
    if stage == 13:  # S7 OUT
        if pending_n is None:
            raise ValueError('S7 OUT without IN')
        points, _ = j3_s7_discrete_points(payload, pending_n)
        return (
            ('valid', slice_bytes(payload, 1, 2, 'valid')),
            ('branch', slice_bytes(payload, 2, 3, 'branch')),
            ('effective_count', slice_bytes(payload, 3, 7, 'effective_count')),
            ('point_details', points),
        )
    if stage == 15:  # S8 OUT: count(4)+count*4+first_pid(4)+ev_count(4)+ev_count*16+hash(8)
        count, = UINT32.unpack_from(slice_bytes(payload, 0, 4, 'inserted_indices'), 0)
        idx_end = 4 + 4 * count
        ev_count, = UINT32.unpack_from(slice_bytes(payload, idx_end + 4, idx_end + 8, 'evicted_cells'), 0)
        ev_end = idx_end + 8 + 16 * ev_count
        return (
            ('inserted_indices', slice_bytes(payload, 0, idx_end, 'inserted_indices')),
            ('first_pid', slice_bytes(payload, idx_end, idx_end + 4, 'first_pid')),
            ('evicted_cells', slice_bytes(payload, idx_end + 4, ev_end, 'evicted_cells')),
            ('map_hash', slice_bytes(payload, ev_end, ev_end + 8, 'map_hash')),
        )
    return ()


def check_finite_bytes(data, fmt, field_name):
    """Verify every float32 ('f') or float64 ('d') in data is finite."""
    if not data:
        return
    item_size = 4 if fmt == 'f' else 8
    if len(data) % item_size != 0:
        raise ValueError(f'{field_name}: misaligned J4 payload ({len(data)} bytes)')
    view = memoryview(data).cast(fmt)
    for value in view:
        if not math.isfinite(value):
            raise ValueError(f'{field_name}: non-finite value in J4 field')


def j4_fields(stage, kind, payload, pending_n):
    """Return ordered (field_name, fmt, raw_bytes) tuples for J4 outputs (spec §4.3, §5.4)."""
    if stage == 3 and kind == 2:  # S2a OUT
        n, = UINT32.unpack_from(slice_bytes(payload, 0, 8, 'points'), 4)
        return (('points', 'f', slice_bytes(payload, 8, 8 + PL_SIZE * n, 'points')),)
    if stage == 4 and kind == 2:  # S2b OUT
        n_out, = UINT32.unpack_from(slice_bytes(payload, 0, 4, 'points'), 0)
        return (('points', 'f', slice_bytes(payload, 4, 4 + PL_SIZE * n_out, 'points')),)
    if stage == 5 and kind == 2:  # S3a OUT
        return (
            ('mean_acc', 'd', slice_bytes(payload, 0, 24, 'mean_acc')),
            ('mean_gyr', 'd', slice_bytes(payload, 24, 48, 'mean_gyr')),
        )
    if stage == 6 and kind == 2:  # S3b OUT
        return (
            ('state', 'd', slice_bytes(payload, 1, 1 + STATE_SIZE, 'state')),
            ('cov', 'd', slice_bytes(payload, 1 + STATE_SIZE, 1 + STATE_SIZE + COV_SIZE, 'cov')),
        )
    if stage == 7 and kind == 2:  # S3c OUT
        if pending_n is None:
            raise ValueError('S3c OUT without IN')
        return (('world_points', 'f', slice_bytes(payload, 0, 16 * pending_n, 'world_points')),)
    if stage in (9, 12) and kind == 2:  # S4i OUT / S4g OUT
        return (('state', 'd', slice_bytes(payload, 16, 16 + STATE_SIZE, 'state')),)
    if stage == 10 and kind == 2:  # S5 OUT
        cov_start = 16 + STATE_SIZE + 16
        return (('cov', 'd', slice_bytes(payload, cov_start, cov_start + COV_SIZE, 'cov')),)
    if stage == 11 and kind == 2:  # S6 OUT
        state_start = 6 + 48
        cov_start = state_start + STATE_SIZE + 16
        return (
            ('z_IMU', 'd', slice_bytes(payload, 6, 54, 'z_IMU')),
            ('state', 'd', slice_bytes(payload, state_start, state_start + STATE_SIZE, 'state')),
            ('cov', 'd', slice_bytes(payload, cov_start, cov_start + COV_SIZE, 'cov')),
        )
    if stage == 13 and kind == 2:  # S7 OUT (spec §5.4: J4 only on covariance-recorded S7)
        if pending_n is None:
            raise ValueError('S7 OUT without IN')
        selected = slice_bytes(payload, 0, 1, 'selected')[0]
        if selected not in (0, 1):
            raise ValueError('invalid S7 selected flag')
        if not selected:
            return ()
        _, pw_start = j3_s7_discrete_points(payload, pending_n)
        pw_end = pw_start + 16 * pending_n
        state_end = pw_end + STATE_SIZE
        cov_start = state_end + 18  # state_hash(8)+cov_hash(8)+state_bad(1)+cov_bad(1)
        cov_end = cov_start + COV_SIZE
        z_rows, = UINT32.unpack_from(slice_bytes(payload, cov_end, cov_end + 4, 'z'), 0)
        z_start = cov_end + 4
        z_end = z_start + 8 * z_rows
        hx_rows, = UINT32.unpack_from(slice_bytes(payload, z_end, z_end + 4, 'h_x'), 0)
        hx_start = z_end + 4
        hx_end = hx_start + 96 * hx_rows
        return (
            ('world_points', 'f', slice_bytes(payload, pw_start, pw_end, 'world_points')),
            ('state', 'd', slice_bytes(payload, pw_end, state_end, 'state')),
            ('cov', 'd', slice_bytes(payload, cov_start, cov_end, 'cov')),
            ('z', 'd', slice_bytes(payload, z_start, z_end, 'z')),
            ('h_x', 'd', slice_bytes(payload, hx_start, hx_end, 'h_x')),
        )
    if stage == 14 and kind == 3:  # S9 EV
        return (
            ('pos', 'd', slice_bytes(payload, 24, 48, 'pos')),
            ('quat', 'd', slice_bytes(payload, 48, 80, 'quat')),
        )
    return ()


def check_stage_outputs(reference, candidate, mode):
    """Compare stage outputs for J3 (discrete) or J4 (bit-exact numeric + finite)."""
    expected = tf.read_header(reference)
    actual = tf.read_header(candidate)
    if expected['mode'] or actual['mode']:
        raise ValueError(f'{mode.upper()} requires two full traces')
    for field in ('input_sha256', 'config_sha256', 'threads'):
        if expected[field] != actual[field]:
            raise ValueError(f'{field} differs between trace headers')
    call = compared = 0
    pending_s3c_n = pending_s7_n = None
    while True:
        left = j1_record(reference, call, 'reference')
        right = j1_record(candidate, call, 'candidate')
        identity = left[0]
        if identity != right[0]:
            raise ValueError(f'{j1_location(identity, call)}: candidate has {j1_location(right[0], call)}')
        stage, kind, _, _ = identity
        if stage == 255:
            for side, stream, payload in (('reference', reference, left[1]), ('candidate', candidate, right[1])):
                reason, count = struct.unpack('<BI', payload)
                if reason != 0 or count != call or stream.read(1):
                    raise ValueError(f'call={call} terminal: invalid or abnormal {side} termination '
                                     f'(reason={reason}, count={count})')
            return dict(records=call, compared=compared, mismatches=0)

        try:
            if (stage, kind) == (7, 1):
                pending_s3c_n, = UINT32.unpack_from(slice_bytes(left[1], STATE_SIZE, STATE_SIZE + 4, 'point_count'), 0)
                cand_n, = UINT32.unpack_from(slice_bytes(right[1], STATE_SIZE, STATE_SIZE + 4, 'point_count'), 0)
                if pending_s3c_n != cand_n:
                    raise ValueError('point_count differs')
            elif (stage, kind) == (13, 1):
                left_cov = slice_bytes(left[1], 20, 21, 'selected')[0]
                right_cov = slice_bytes(right[1], 20, 21, 'selected')[0]
                if left_cov not in (0, 1) or right_cov not in (0, 1):
                    raise ValueError('invalid S7 covariance flag')
                if left_cov != right_cov:
                    raise ValueError('selected differs')
                n_off = 21 + (COV_SIZE if left_cov else 0) + 8
                pending_s7_n, = UINT32.unpack_from(slice_bytes(left[1], n_off, n_off + 4, 'point_count'), 0)
                cand_n, = UINT32.unpack_from(slice_bytes(right[1], n_off, n_off + 4, 'point_count'), 0)
                if pending_s7_n != cand_n:
                    raise ValueError('point_count differs')
        except (ValueError, IndexError, struct.error) as exc:
            raise ValueError(f'{j1_location(identity, call)}: {exc}') from exc

        pending_n = pending_s3c_n if stage == 7 else pending_s7_n if stage == 13 else None
        if mode == 'j3':
            if kind == 2 and stage in (3, 4, 5, 6, 7, 11, 13, 15):
                compared += 1
                if left[1] != right[1]:
                    try:
                        ref_fields = j3_fields(stage, kind, left[1], pending_n)
                        cand_fields = j3_fields(stage, kind, right[1], pending_n)
                        for (name, ref_val), (cand_name, cand_val) in zip(ref_fields, cand_fields):
                            if name != cand_name or ref_val != cand_val:
                                raise ValueError(f'{name} differs')
                        if len(ref_fields) != len(cand_fields):
                            raise ValueError('field structure differs')
                    except (ValueError, IndexError, struct.error) as exc:
                        raise ValueError(f'{j1_location(identity, call)}: {exc}') from exc
        else:
            if (kind == 2 and stage in (3, 4, 5, 6, 7, 9, 10, 11, 12, 13)) or (stage == 14 and kind == 3):
                try:
                    if stage == 13 and kind == 2:
                        ref_sel = slice_bytes(left[1], 0, 1, 'selected')[0]
                        cand_sel = slice_bytes(right[1], 0, 1, 'selected')[0]
                        if ref_sel != cand_sel:
                            raise ValueError('selected differs')
                    cand_fields = j4_fields(stage, kind, right[1], pending_n)
                    if cand_fields:
                        compared += 1
                    for name, fmt, cand_bytes in cand_fields:
                        check_finite_bytes(cand_bytes, fmt, name)
                    if left[1] != right[1]:
                        ref_fields = j4_fields(stage, kind, left[1], pending_n)
                        if len(ref_fields) != len(cand_fields):
                            raise ValueError('field structure differs')
                        for (name, _, ref_bytes), (cand_name, _, cand_bytes) in zip(ref_fields, cand_fields):
                            if name != cand_name or ref_bytes != cand_bytes:
                                raise ValueError(f'{name} differs')
                except (ValueError, IndexError, struct.error) as exc:
                    raise ValueError(f'{j1_location(identity, call)}: {exc}') from exc

        if (stage, kind) == (7, 2):
            pending_s3c_n = None
        elif (stage, kind) == (13, 2):
            pending_s7_n = None
        call += 1


def check_j3(reference, candidate):
    """Compare discrete J3 outputs (excluding S7 exception floats)."""
    return check_stage_outputs(reference, candidate, 'j3')


def check_j4(reference, candidate):
    """Compare numeric J4 outputs bit-for-bit and reject non-finite values."""
    return check_stage_outputs(reference, candidate, 'j4')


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
        'For a normal J1/J3/J4 verdict, first run trace_format.py check on both full traces. '
        'J1/J3/J4 compare selected fields in call order.'))
    parser.add_argument('command', choices=['j1', 'j2', 'j3', 'j4', 'j5'])
    parser.add_argument('trace', type=Path)
    parser.add_argument('candidate', type=Path, nargs='?', help='candidate trace for J1/J3/J4')
    parser.add_argument('--config', type=Path, help='YAML used to record the trace (required for J2)')
    args = parser.parse_args()
    if args.command == 'j2' and args.config is None:
        parser.error('j2 requires --config')
    needs_candidate = args.command in ('j1', 'j3', 'j4')
    if needs_candidate != (args.candidate is not None):
        parser.error('j1, j3, and j4 require a candidate trace')
    try:
        with args.trace.open('rb') as stream:
            if args.command in ('j1', 'j3', 'j4'):
                with args.candidate.open('rb') as candidate:
                    checker = {'j1': check_j1, 'j3': check_j3, 'j4': check_j4}[args.command]
                    result = checker(stream, candidate)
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
