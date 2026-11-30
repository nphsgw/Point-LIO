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


def omit_first_imu_initialization(source, destination):
    with source.open('rb') as reader, destination.open('wb') as writer:
        tf.read_header(reader)
        header_size = reader.tell()
        reader.seek(0)
        writer.write(tf.exact(reader, header_size))
        removed = 0
        while True:
            stage, kind, call, frame, group, length = RECORD_HEADER.unpack(tf.exact(reader, RECORD_HEADER.size))
            payload = tf.exact(reader, length)
            if stage == 5 and frame == 0:
                if kind == 2:
                    assert payload[53] == 1, 'selected initialization must keep its flag true'
                removed += 1
                continue
            if stage == 255:
                assert removed == 2
                reason, count = struct.unpack('<BI', payload)
                payload = struct.pack('<BI', reason, count - removed)
            writer.write(RECORD_HEADER.pack(stage, kind, call - removed, frame, group, length))
            writer.write(payload)
            if stage == 255:
                break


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
            after_init_call = next(n for stage, _, n, _, _, _ in records(stream)
                                   if n > call and stage == 2)
        run(args.binary, plin, args.config, changed, error=f'call={after_init_call} S1b')

        # An initialization OUT must be present even if its flag stays true.
        shutil.copyfile(normal, changed)
        with normal.open('rb') as stream:
            for stage, kind, call, _, _, length in records(stream):
                start = stream.tell()
                if (stage, kind) == (5, 2) and tf.exact(stream, length)[53] == 1:
                    kind_offset = start - RECORD_HEADER.size + 1
                    break
            else:
                raise AssertionError('no S3a OUT with continued initialization')
        for bad_kind in (3, 1):
            with changed.open('r+b') as stream:
                stream.seek(kind_offset)
                stream.write(bytes((bad_kind,)))
            run(args.binary, plin, args.config, changed, error=f'call={call} S3a')

        omit_first_imu_initialization(normal, changed)
        run(args.binary, plin, args.config, changed, error='missing S3a OUT')

        # Keep the queue snapshot well formed, but use the wrong accepted IMU
        # as imu_last in the final S4g IN. S1b must see the wrong identifier.
        last_group = None
        with normal.open('rb') as stream:
            for stage, kind, call, _, _, _ in records(stream):
                if (stage, kind) == (12, 1):
                    last_group = call
                elif stage == 2 and last_group is not None:
                    after_queue_call = call
                    break
            else:
                raise AssertionError('no S1b follows the last S4g IN of a frame')

        def wrong_last(stage, kind, call, payload):
            if call != last_group:
                return None
            assert (stage, kind) == (12, 1) and payload[32:36] != payload[36:40]
            return 32, payload[36:40]

        mutate(normal, changed, wrong_last)
        run(args.binary, plin, args.config, changed, error=f'call={after_queue_call} S1b')

        shutil.copyfile(normal, changed)
        with changed.open('r+b') as stream:
            for stage, kind, call, _, group, _ in records(stream):
                if (stage, kind, call) == (12, 2, last_group + 1):
                    stream.seek(stream.tell() - RECORD_HEADER.size + 10)
                    stream.write(struct.pack('<I', group + 1))
                    break
            else:
                raise AssertionError('no S4g OUT follows the selected S4g IN')
        run(args.binary, plin, args.config, changed, error=f'call={call} S4g')

        shutil.copyfile(normal, changed)
        with changed.open('r+b') as stream:
            stream.truncate(changed.stat().st_size - 23)
        run(args.binary, plin, args.config, changed, error='missing trace terminal')


if __name__ == '__main__':
    main()
