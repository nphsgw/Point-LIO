"""Select clock injections that reach prediction and output, then verify their effects."""
import argparse
import bisect
import math
from pathlib import Path
import re
import struct

import trace_format as tf


SHIFT = 0.001
HEADER = struct.Struct('<BBIIII')
OBSERVED = {(1, 3), (2, 3), (8, 1), (9, 1), (9, 2), (14, 3)}


def events(path):
    with path.open('rb') as stream:
        if tf.read_header(stream)['mode'] != 0:
            raise ValueError('expected a full trace')
        while True:
            stage, kind, call, frame, group, length = HEADER.unpack(tf.exact(stream, HEADER.size))
            if stage == 255:
                return
            if (stage, kind) in OBSERVED:
                payload = tf.exact(stream, length)
                yield (stage, kind), call, frame, group, tf.decode_payload(stage, kind, payload)
            else:
                stream.seek(length, 1)


def stamp(data):
    return data['sec'] + data['nsec'] * 1e-9


def select_targets(path):
    imu_stamps = []
    imu_calls = {}
    imu = lidar = None
    sync = None
    group_time = None
    for key, call, frame, _, data in events(path):
        if key == (1, 3) and data['type'] == 0 and data['result'] == 0:
            bisect.insort(imu_stamps, stamp(data))
            imu_calls[data['rec']] = call
        elif key == (2, 3):
            sync = call, frame, data, imu_stamps[-1] if imu_stamps else -math.inf
        elif key == (8, 1):
            group_time = data['current']
        elif key == (9, 1) and imu is None:
            rec = data['imu_rec']
            time = data['imu_time']
            next_imu = bisect.bisect_right(imu_stamps, time)
            # Preserve the order of accepted IMU messages and keep this prediction in the group.
            if (rec in imu_calls and group_time is not None and time + SHIFT < group_time
                    and next_imu - bisect.bisect_left(imu_stamps, time) == 1
                    and next_imu < len(imu_stamps) and time + SHIFT < imu_stamps[next_imu]):
                imu = rec, imu_calls[rec]
        elif key == (14, 3) and lidar is None and sync and frame == sync[1]:
            sync_call, _, sync_data, latest_imu = sync
            # The same received IMU must still be sufficient to synchronize the shifted frame.
            if sync_data['end'] + SHIFT < latest_imu:
                lidar = sync_data['lidar_rec'], sync_call
        if imu is not None and lidar is not None:
            return (*imu, *lidar)
    raise ValueError('no usable IMU prediction or LiDAR output for the +1 ms injections')


def clock_values(path, mode, rec):
    source = None
    prediction = None
    for key, call, frame, group, data in events(path):
        if mode == 'imu-clock':
            if key == (1, 3) and data['rec'] == rec and data['type'] == 0 and data['result'] == 0:
                source = data
            elif key == (9, 1) and data['imu_rec'] == rec:
                prediction = frame, group, data
            elif key == (9, 2) and prediction and (frame, group) == prediction[:2] and source:
                inlet = prediction[2]
                return (frame, group), (inlet['imu_time'], data['predict_last'], data['dt']), stamp(source)
        elif key == (2, 3) and data['lidar_rec'] == rec:
            source = frame, data
        elif key == (14, 3) and source and frame == source[0]:
            return (frame,), (source[1]['begin'], source[1]['end'], data['time']), stamp(data)
    raise ValueError(f'{path}: {mode} rec={rec} did not reach the required stage')


def check_effects(reference, candidate, mode, rec):
    ref_location, ref_values, ref_stamp = clock_values(reference, mode, rec)
    location, values, final_stamp = clock_values(candidate, mode, rec)
    if location != ref_location:
        raise ValueError(f'{mode} rec={rec}: expected frame/group {ref_location}, got {location}')
    if mode == 'imu-clock':
        if (ref_values[0] != ref_stamp or values[0] != final_stamp
                or ref_values[1] != ref_values[0] or values[1] != values[0]):
            raise ValueError(f'{mode} rec={rec}: prediction did not use the received IMU time')
        names = ('S4i IN imu_time', 'S4i OUT predict_last', 'S4i OUT dt')
    else:
        if ref_values[1] != ref_values[2] or values[1] != values[2]:
            raise ValueError(f'{mode} rec={rec}: S9 time differs from the frame end')
        names = ('S1b begin', 'S1b end', 'S9 time')
    # Unix epoch timestamps are large. Allow binary64 rounding in toSec(), time
    # subtraction and the ROS stamp round trip. This is an injection test, not J1's bit comparison.
    rounding = 2 * max(math.ulp(ref_stamp), math.ulp(final_stamp)) + 2e-9
    for name, old, new in zip((*names, 'ROS sec/nsec'), (*ref_values, ref_stamp), (*values, final_stamp)):
        if not math.isclose(new - old, SHIFT, rel_tol=0, abs_tol=rounding):
            raise ValueError(f'{mode} rec={rec}: {name} shifted by {new - old:.12g}, expected +1 ms')
        print(f'{mode} rec={rec} frame/group={location} {name}: {old:.17g} -> {new:.17g}')


def input_counts(path):
    match = re.search(r'^records imu=(\d+) lidar=(\d+) odometry=\d+ cloud_frames=\d+$',
                      path.read_text(), re.MULTILINE)
    if not match:
        raise ValueError(f'{path}: missing final input counts')
    return tuple(map(int, match.groups()))


def check_skipped_input(reference, candidate):
    before_imu, before_lidar = input_counts(reference)
    imu, lidar = input_counts(candidate)
    if (imu, lidar) != (before_imu - 1, before_lidar):
        raise ValueError(f'expected one skipped IMU record, got IMU {before_imu} -> {imu} '
                         f'and LiDAR {before_lidar} -> {lidar}')
    print(f'skip: IMU {before_imu} -> {imu}, LiDAR {before_lidar} -> {lidar}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    subparsers = parser.add_subparsers(dest='command', required=True)
    select = subparsers.add_parser('select')
    select.add_argument('reference', type=Path)
    check = subparsers.add_parser('check')
    check.add_argument('reference', type=Path)
    check.add_argument('candidate', type=Path)
    check.add_argument('mode', choices=('imu-clock', 'lidar-clock'))
    check.add_argument('rec', type=int)
    skip = subparsers.add_parser('check-skip')
    skip.add_argument('reference', type=Path)
    skip.add_argument('candidate', type=Path)
    args = parser.parse_args()
    try:
        if args.command == 'select':
            print(*select_targets(args.reference))
        elif args.command == 'check':
            check_effects(args.reference, args.candidate, args.mode, args.rec)
        else:
            check_skipped_input(args.reference, args.candidate)
    except (OSError, ValueError) as exc:
        parser.exit(1, f'{exc}\n')


if __name__ == '__main__':
    main()
