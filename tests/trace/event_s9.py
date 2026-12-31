"""Extract B S9 inputs for Rust replay, or check the resulting (pos,q) records."""
import argparse
import math
from pathlib import Path
import struct

from compare_trace import j1_record, j3_s7_discrete_points
import trace_format as tf


def check(b, c):
    if len(b) != 7 or len(c) != 7 or not all(math.isfinite(x) for x in (*b, *c)):
        raise ValueError("invalid pose")
    if struct.pack("<3d", *b[:3]) != struct.pack("<3d", *c[:3]):
        raise ValueError("position mismatch")
    q, p = b[3:], c[3:]
    sign = -1 if sum(x*y for x, y in zip(q, p)) < 0 else 1
    scale = max(map(abs, q))
    if any(abs(x-sign*y) > 2**-47 * (scale+abs(x)) for x, y in zip(q, p)):
        raise ValueError("quaternion mismatch")


def records(stream):
    header = tf.read_header(stream)
    if header['writer'] or header['mode']:
        raise ValueError("expected B full trace")
    last = None
    n = 0
    call = 0
    while True:
        (stage, kind, frame, _), raw = j1_record(stream, call, 'B')
        if stage == 255:
            if raw != struct.pack('<BI', 0, call) or stream.read(1):
                raise ValueError('abnormal terminal')
            return
        if stage == 13:
            if kind == 1:
                n, = struct.unpack_from('<I', raw, 29 + 7200*raw[20])
            else:
                last = frame, n, raw
        if stage == 14:
            if not last or last[0] != frame:
                raise ValueError('S9 missing S7')
            _, count, payload = last
            _, start = j3_s7_discrete_points(payload, count)
            start += 16*count
            state = payload[start:start+336]
            if len(state) != 336 or struct.pack('<Q', tf.xxhash64(state)) != raw[:8]:
                raise ValueError('S9 state hash mismatch')
            yield call, state[:96], struct.unpack_from('<7d', raw, 24)
            last = None
        call += 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trace', type=Path)
    parser.add_argument('inputs', type=Path)
    parser.add_argument('--candidate', type=Path)
    args = parser.parse_args()
    with args.trace.open('rb') as f:
        rows = list(records(f))
    if not rows:
        raise ValueError("no S9 records")
    data = b''.join(state for _, state, _ in rows)
    if args.candidate:
        if args.inputs.read_bytes() != data:
            raise ValueError("wrong B inputs")
        output = args.candidate.read_bytes()
        if len(output) != 56*len(rows):
            raise ValueError("wrong candidate count")
    else:
        with args.inputs.open('xb') as f:
            f.write(data)
    for i, (call, _, b) in enumerate(rows):
        c = struct.unpack_from('<7d', output, i*56) if args.candidate else b
        try:
            check(b, c)
        except ValueError as exc:
            raise ValueError(f'call={call} S9 {exc}') from exc
        j = max(range(7), key=lambda k: abs(b[k]))
        bad = list(c)
        bad[j] *= 1 + 1e-9
        try:
            check(b, bad)
        except ValueError:
            continue
        raise ValueError(f'call={call} S9 missed perturbation')
    print(f"S9 records={len(rows)} fixed perturbations detected={len(rows)} candidate={args.candidate}")


if __name__ == '__main__':
    main()
