"""Select expected J2 wiring injection targets from a reference trace and verify them."""
import argparse
import json
from pathlib import Path
import re
import struct

import compare_trace as compare
import trace_format as tf

INJECTIONS = ('s2b-points', 's6-imu', 's4g-cov', 's7-state', 's9-state')
HEADER = struct.Struct('<BBIIII')
ODOM_RECORD = struct.Struct('<II7d36d')
OBSERVED = {(4, 1), (7, 1), (7, 2), (9, 2), (11, 1), (11, 2), (12, 1), (12, 2), (13, 1), (13, 2), (14, 3)}

EXPECTED_PATTERNS = {
    's2b-points': r'(point count|points hash) differs from S2a OUT / empty input$',
    's6-imu': r'IMU angular/acceleration differ from S1a EV$',
    's4g-cov': r'covariance hash differs from preceding OUT$',
    's7-state': r'state hash differs from preceding OUT$',
    's9-state': r'state hash differs from last S4-S7 OUT$',
}


def scan_records(path, observed=OBSERVED):
    with path.open('rb') as stream:
        if tf.read_header(stream)['mode'] != 0:
            raise ValueError('expected a full trace')
        while True:
            stage, kind, call, frame, group, length = HEADER.unpack(tf.exact(stream, HEADER.size))
            if stage == 255:
                return
            if (stage, kind) in observed:
                payload = tf.exact(stream, length)
                yield (stage, kind), call, frame, group, payload
            else:
                stream.seek(length, 1)


def select_targets(reference_path):
    """Find the first call where each wiring injection activates in the reference trace."""
    targets = {}
    map_ready = False
    last_s3c_n = None
    prev_s2b = None
    prev_s6_imu = None
    s6_cov_changed = False
    prev_s6_cov_hash = None
    prev_s4g_in_state = None
    s4g_state_changed = False
    last_s7_n = None
    last_s7_in_state = None
    last_s7_state_changed = False
    s9_index = 0

    for (stage, kind), call, frame, group, payload in scan_records(reference_path):
        if (stage, kind) == (7, 1):
            last_s3c_n, = struct.unpack_from('<I', payload, 336)
        elif (stage, kind) == (7, 2):
            if tf.decode_payload(7, 2, payload, last_s3c_n)['created']:
                map_ready = True

        elif (stage, kind) == (4, 1) and map_ready and 's2b-points' not in targets:
            n, points_hash = struct.unpack_from('<IQ', payload, 0)
            if n > 0:
                if prev_s2b is not None and (n, points_hash) != prev_s2b:
                    targets['s2b-points'] = dict(
                        call=call, stage='S2b', kind='IN', frame=frame, group=None,
                        previous=dict(n=prev_s2b[0], hash=f'{prev_s2b[1]:016x}'),
                    )
                else:
                    prev_s2b = (n, points_hash)

        elif (stage, kind) == (9, 2):
            s6_cov_changed = False

        elif (stage, kind) == (11, 1):
            _, cov_hash = struct.unpack_from('<QQ', payload, 0)
            imu_bytes = payload[16:64]
            prev_s6_cov_hash = cov_hash
            if 's6-imu' not in targets:
                if prev_s6_imu is not None and imu_bytes != prev_s6_imu:
                    targets['s6-imu'] = dict(
                        call=call, stage='S6', kind='IN', frame=frame, group=group,
                        previous=dict(imu_hex=prev_s6_imu.hex()),
                    )
                else:
                    prev_s6_imu = imu_bytes

        elif (stage, kind) == (11, 2):
            # S6 OUT: 54 bytes (6*B + 6*f64) + STATE(336) + state_hash(8) + cov_hash(8)
            cov_hash, = struct.unpack_from('<Q', payload, 54 + 336 + 8)
            s6_cov_changed = (prev_s6_cov_hash is not None and cov_hash != prev_s6_cov_hash)

        elif (stage, kind) == (12, 1):
            state_hash, _ = struct.unpack_from('<QQ', payload, 0)
            prev_s4g_in_state = state_hash
            s4g_state_changed = False
            if 's4g-cov' not in targets and s6_cov_changed:
                targets['s4g-cov'] = dict(
                    call=call, stage='S4g', kind='IN', frame=frame, group=group,
                    previous=dict(cov_hash=f'{prev_s6_cov_hash:016x}'),
                )
            s6_cov_changed = False

        elif (stage, kind) == (12, 2):
            # S4g OUT: 2*f64(16) + STATE(336) + state_hash(8)
            state_hash, = struct.unpack_from('<Q', payload, 16 + 336)
            s4g_state_changed = (prev_s4g_in_state is not None and state_hash != prev_s4g_in_state)

        elif (stage, kind) == (13, 1):
            _, state_hash = struct.unpack_from('<IQ', payload, 0)
            cov_present = payload[20]
            last_s7_n, = struct.unpack_from('<I', payload, 21 + (7200 if cov_present else 0) + 8)
            last_s7_in_state = state_hash
            if 's7-state' not in targets and s4g_state_changed:
                targets['s7-state'] = dict(
                    call=call, stage='S7', kind='IN', frame=frame, group=group,
                    previous=dict(state_hash=f'{prev_s4g_in_state:016x}'),
                )
            s4g_state_changed = False

        elif (stage, kind) == (13, 2):
            data = tf.decode_payload(13, 2, payload, last_s7_n)
            last_s7_state_changed = (last_s7_in_state is not None and data['state_hash'] != last_s7_in_state)

        elif (stage, kind) == (14, 3):
            if 's9-state' not in targets and last_s7_state_changed:
                targets['s9-state'] = dict(
                    call=call, stage='S9', kind='EV', frame=frame, group=None,
                    s9_index=s9_index,
                    previous=dict(state_hash=f'{last_s7_in_state:016x}'),
                )
            s9_index += 1
            last_s7_state_changed = False

        if len(targets) == len(INJECTIONS):
            return targets

    missing = [name for name in INJECTIONS if name not in targets]
    raise ValueError(f'reference trace lacks targets for: {", ".join(missing)}')


def read_record_at(path, target_call):
    with path.open('rb') as stream:
        if tf.read_header(stream)['mode'] != 0:
            raise ValueError('expected a full trace')
        while True:
            stage, kind, call, frame, group, length = HEADER.unpack(tf.exact(stream, HEADER.size))
            if stage == 255:
                raise ValueError(f'{path}: call={target_call} not found before terminal')
            if call == target_call:
                return (stage, kind, frame, group), tf.exact(stream, length)
            stream.seek(length, 1)


def verify_previous_value(candidate_path, mode, target):
    """Confirm the injected call actually received the previous stage output."""
    call = target['call']
    (stage, kind, frame, group), payload = read_record_at(candidate_path, call)
    expected_stage = tf.STAGE_NAMES[stage]
    expected_kind = tf.KIND_NAMES[kind]
    actual_group = None if group == tf.NONE else group
    if (expected_stage, expected_kind, frame, actual_group) != (
        target['stage'], target['kind'], target['frame'], target['group']
    ):
        raise ValueError(
            f'{mode}: call={call} identity mismatch: got {expected_stage} {expected_kind} '
            f'frame={frame} group={actual_group}'
        )
    prev = target['previous']
    if mode == 's2b-points':
        n, points_hash = struct.unpack_from('<IQ', payload, 0)
        if (n, f'{points_hash:016x}') != (prev['n'], prev['hash']):
            raise ValueError(
                f'{mode}: call={call} S2b IN got (n={n}, hash={points_hash:016x}), '
                f'expected previous (n={prev["n"]}, hash={prev["hash"]})'
            )
    elif mode == 's6-imu':
        actual_hex = payload[16:64].hex()
        if actual_hex != prev['imu_hex']:
            raise ValueError(f'{mode}: call={call} S6 IN IMU bytes do not match previous S6 IMU')
    elif mode == 's4g-cov':
        _, cov_hash = struct.unpack_from('<QQ', payload, 0)
        if f'{cov_hash:016x}' != prev['cov_hash']:
            raise ValueError(
                f'{mode}: call={call} S4g IN cov_hash={cov_hash:016x}, expected previous {prev["cov_hash"]}'
            )
    elif mode == 's7-state':
        _, state_hash = struct.unpack_from('<IQ', payload, 0)
        if f'{state_hash:016x}' != prev['state_hash']:
            raise ValueError(
                f'{mode}: call={call} S7 IN state_hash={state_hash:016x}, expected previous {prev["state_hash"]}'
            )
    elif mode == 's9-state':
        state_hash, = struct.unpack_from('<Q', payload, 0)
        if f'{state_hash:016x}' != prev['state_hash']:
            raise ValueError(
                f'{mode}: call={call} S9 EV state_hash={state_hash:016x}, expected previous {prev["state_hash"]}'
            )


def verify_injection(reference_path, candidate_path, config_path, mode, target):
    """Verify header alignment, format validity, previous-output delivery, and J2 first-mismatch location."""
    if mode not in EXPECTED_PATTERNS:
        raise ValueError(f'unknown injection mode: {mode}')
    with reference_path.open('rb') as ref_stream, candidate_path.open('rb') as cand_stream:
        ref_header = tf.read_header(ref_stream)
        cand_header = tf.read_header(cand_stream)
    for field in ('input_sha256', 'config_sha256', 'threads'):
        if ref_header[field] != cand_header[field]:
            raise ValueError(f'{mode}: trace header {field} differs from reference')
    with candidate_path.open('rb') as stream:
        tf.check(stream)
    verify_previous_value(candidate_path, mode, target)
    try:
        with candidate_path.open('rb') as stream:
            compare.check_j2(stream, config_path)
    except ValueError as exc:
        message = str(exc)
    else:
        raise ValueError(f'{mode}: J2 unexpectedly passed on {candidate_path}')

    group_label = '-' if target['group'] is None else str(target['group'])
    prefix = f'call={target["call"]} {target["stage"]} {target["kind"]} frame={target["frame"]} group={group_label}: '
    pattern = rf'^{re.escape(prefix)}{EXPECTED_PATTERNS[mode]}'
    if not re.search(pattern, message):
        raise ValueError(f'{mode}: unexpected J2 message: {message!r} (expected {pattern!r})')
    return dict(mode=mode, call=target['call'], stage=target['stage'], kind=target['kind'],
                frame=target['frame'], group=target['group'], message=message)


def verify_s9_odom(reference_odom_path, candidate_odom_path, candidate_trace_path, target):
    """Confirm s9-state injection also changed the emitted odometry pose in odom.bin."""
    index = target['s9_index']
    if index < 0:
        raise ValueError(f's9-state: invalid negative s9_index={index}')
    ref_raw = reference_odom_path.read_bytes()
    cand_raw = candidate_odom_path.read_bytes()
    for label, raw in (('reference', ref_raw), ('candidate', cand_raw)):
        if len(raw) % ODOM_RECORD.size != 0:
            raise ValueError(f's9-state: {label} odom.bin size {len(raw)} is not a multiple of {ODOM_RECORD.size}')
    offset = index * ODOM_RECORD.size
    if offset + ODOM_RECORD.size > len(ref_raw) or offset + ODOM_RECORD.size > len(cand_raw):
        raise ValueError(f's9-state: odom.bin shorter than expected s9_index={index}')
    ref_stamp = ref_raw[offset:offset + 8]
    cand_stamp = cand_raw[offset:offset + 8]
    ref_pose = ref_raw[offset + 8:offset + 64]
    cand_pose = cand_raw[offset + 8:offset + 64]
    if cand_stamp != ref_stamp:
        raise ValueError(f's9-state: odom.bin record {index} timestamp unexpectedly changed')
    if cand_pose == ref_pose:
        raise ValueError(f's9-state: odom.bin record {index} pose did not change')
    (stage, kind, _, _), payload = read_record_at(candidate_trace_path, target['call'])
    # S9 EV: state_hash(8) + time(8) + sec(4) + nsec(4) + pos(24) + quat(32) + shoemake(1)
    if (stage, kind) != (14, 3) or len(payload) != 81:
        raise ValueError(f's9-state: call={target["call"]} is not a valid S9 EV record')
    if cand_stamp != payload[16:24]:
        raise ValueError(f's9-state: odom.bin record {index} timestamp differs from injected S9 EV payload')
    if cand_pose != payload[24:80]:
        raise ValueError(f's9-state: odom.bin record {index} pose differs from injected S9 EV payload')
    return dict(s9_index=index, pose_changed=True, matches_s9_ev=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='command', required=True)
    sel = sub.add_parser('select')
    sel.add_argument('reference', type=Path)

    ver = sub.add_parser('verify')
    ver.add_argument('reference', type=Path)
    ver.add_argument('candidate', type=Path)
    ver.add_argument('config', type=Path)
    ver.add_argument('mode', choices=INJECTIONS)
    ver.add_argument('targets_json', type=Path)

    odom = sub.add_parser('verify-s9-odom')
    odom.add_argument('reference_odom', type=Path)
    odom.add_argument('candidate_odom', type=Path)
    odom.add_argument('candidate_trace', type=Path)
    odom.add_argument('targets_json', type=Path)

    args = parser.parse_args()
    try:
        if args.command == 'select':
            print(json.dumps(select_targets(args.reference), sort_keys=True))
        elif args.command == 'verify':
            targets = json.loads(args.targets_json.read_text())
            result = verify_injection(args.reference, args.candidate, args.config, args.mode, targets[args.mode])
            print(json.dumps(result, sort_keys=True))
        else:
            targets = json.loads(args.targets_json.read_text())
            result = verify_s9_odom(args.reference_odom, args.candidate_odom,
                                    args.candidate_trace, targets['s9-state'])
            print(json.dumps(result, sort_keys=True))
    except (OSError, ValueError, KeyError, json.JSONDecodeError) as exc:
        parser.exit(1, f'{exc}\n')


if __name__ == '__main__':
    main()
