"""Exercise S1 replay against complete traces from pointlio_offline."""
import argparse
import os
from pathlib import Path
import shutil
import struct
import subprocess
import tempfile

import trace_format as tf


RECORD_HEADER = struct.Struct('<BBIIII')


def run(binary, plin, config, trace, *, counts=None, error=None, threads='1'):
    env = {**os.environ, 'OMP_NUM_THREADS': threads}
    result = subprocess.run([binary, plin, config, trace], capture_output=True, text=True, env=env)
    if error is None:
        assert result.returncode == 0, result.stderr
        assert counts is not None
        summary = result.stdout.strip().splitlines()[-1]
        assert summary == f'S1a={counts[0]} S1b={counts[1]} matched', result.stdout
        print(summary)
    else:
        assert result.returncode == 1 and error in result.stderr, (error, result)


def records(stream):
    tf.read_header(stream)
    while True:
        fields = RECORD_HEADER.unpack(tf.exact(stream, RECORD_HEADER.size))
        start = stream.tell()
        yield fields
        if fields[0] == 255:
            return
        stream.seek(start + fields[-1])


def mutate(source, destination, select):
    # Copy each record unchanged until the first selected field.
    shutil.copyfile(source, destination)
    with destination.open('r+b') as stream:
        for stage, kind, call, frame, group, length in records(stream):
            if stage not in (1, 2, 5, 12):
                continue
            start = stream.tell()
            payload = tf.exact(stream, length)
            change = select(stage, kind, call, payload)
            if change is not None:
                offset, value = change
                stream.seek(start + offset)
                stream.write(value)
                return call
        raise AssertionError('no record matched the mutation')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('binary', type=Path)
    parser.add_argument('fixtures', type=Path)
    parser.add_argument('config', type=Path)
    args = parser.parse_args()
    normal = args.fixtures / 'full-no-thin/trace.bin'
    plin = args.fixtures / 'synthetic.plin'
    run(args.binary, plin, args.config, normal, counts=(305, 14))
    run(args.binary, args.fixtures / 'modified.plin', args.config,
        args.fixtures / 'modified-full/trace.bin', counts=(305, 12))

    with tempfile.TemporaryDirectory(prefix='trace-replay-') as directory:
        temp = Path(directory)
        config = temp / 'changed.yaml'
        config.write_bytes(args.config.read_bytes() + b'\n')
        run(args.binary, plin, config, normal, error='config SHA256 mismatch')
        run(args.binary, args.fixtures / 'modified.plin', args.config, normal, error='input SHA256 mismatch')
        run(args.binary, plin, args.config, normal, error='OMP_NUM_THREADS', threads='2')
        run(args.binary, plin, args.config, args.fixtures / 'divergence-no-thin/trace.bin',
            error='full B trace')

        changed = temp / 'changed.bin'
        call = mutate(normal, changed, lambda s, k, c, p:
                      (10, bytes((p[10] ^ 1,))) if (s, k) == (1, 3) and len(p) == 62 else None)
        run(args.binary, plin, args.config, changed, error=f'call={call} S1a')

        call = mutate(normal, changed, lambda s, k, c, p:
                      (8, bytes((p[8] ^ 1,))) if (s, k) == (2, 3) else None)
        run(args.binary, plin, args.config, changed, error=f'call={call} S1b')

        # Preserve a syntactically valid S3a OUT, but withhold the transition
        # out of initialization. The next synchronization must disagree.
        call = mutate(normal, changed, lambda s, k, c, p:
                      (53, b'\x01') if (s, k) == (5, 2) and p[53] == 0 else None)
        with normal.open('rb') as stream:
            next_call = next(next_call for stage, _, next_call, _, _, _ in records(stream)
                             if next_call > call and stage == 2)
        run(args.binary, plin, args.config, changed, error=f'call={next_call} S1b')

        # Keep the queue snapshot well formed, but use the wrong accepted IMU
        # as imu_last in the final S4g IN. S1b must see the wrong identifier.
        last_group = None
        with normal.open('rb') as stream:
            for stage, kind, next_call, _, _, _ in records(stream):
                if (stage, kind) == (12, 1):
                    last_group = next_call
                elif stage == 2 and last_group is not None:
                    break
            else:
                raise AssertionError('no S1b follows the last S4g IN of a frame')

        def wrong_last(stage, kind, call, payload):
            if call != last_group:
                return None
            assert (stage, kind) == (12, 1) and payload[32:36] != payload[36:40]
            return 32, payload[36:40]

        mutate(normal, changed, wrong_last)
        run(args.binary, plin, args.config, changed, error=f'call={next_call} S1b')

        shutil.copyfile(normal, changed)
        with changed.open('r+b') as stream:
            stream.truncate(changed.stat().st_size - 23)
        run(args.binary, plin, args.config, changed, error='missing trace terminal')


if __name__ == '__main__':
    main()
