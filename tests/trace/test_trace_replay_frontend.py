"""Check replay of S2a, S2b and S3a through S3c on B traces."""
import argparse
import os
from pathlib import Path
import shutil
import struct
import subprocess
import tempfile

from test_trace_replay import records


def replay(binary, plin, config, trace):
    env = {**os.environ, 'OMP_NUM_THREADS': '1'}
    return subprocess.run([binary, plin, config, trace, '--through-s3c'],
                          capture_output=True, text=True, env=env)


def damage(source, destination, stage, kind, offset, replacement, condition=lambda payload: True):
    shutil.copyfile(source, destination)
    with destination.open('r+b') as stream:
        for actual_stage, actual_kind, call, _, _, size in records(stream):
            if (actual_stage, actual_kind) != (stage, kind):
                continue
            start = stream.tell()
            payload = stream.read(size)
            if condition(payload):
                stream.seek(start + (offset if offset >= 0 else size + offset))
                stream.write(replacement(payload))
                return call
    raise AssertionError(f'no stage {stage}, kind {kind} to mutate')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('binary', type=Path)
    parser.add_argument('fixtures', type=Path)
    parser.add_argument('config', type=Path)
    args = parser.parse_args()
    normal = args.fixtures / 'full-no-thin/trace.bin'
    plin = args.fixtures / 'synthetic.plin'
    for trace, config, map_calls in (
        (normal, args.config, 1),
        (args.fixtures / 'map20000-full/trace.bin', args.fixtures / 'map20000.yaml', 2),
    ):
        result = replay(args.binary, plin, config, trace)
        assert result.returncode == 0, result.stderr
        summary = result.stdout.strip().splitlines()[-1]
        assert summary == f'S2a=15 S2b=14 S3a=3 S3b=1 S3c={map_calls} matched', result.stdout
        print(summary)

    with tempfile.TemporaryDirectory(prefix='trace-replay-frontend-') as directory:
        changed = Path(directory) / 'trace.bin'

        # Change only a field of each recorded OUT. The replay input stays the same.
        for stage, label, offset in ((3, 'S2a', 8), (4, 'S2b', 4), (5, 'S3a', 0),
                                     (6, 'S3b', 0), (7, 'S3c', 0)):
            def replacement(payload):
                if stage == 6:
                    return bytes(((payload[0] + 1) % 3,))
                return bytes((payload[offset] ^ 1,))

            call = damage(normal, changed, stage, 2, offset, replacement,
                          lambda p: stage != 4 or struct.unpack_from('<I', p)[0] > 0)
            result = replay(args.binary, plin, args.config, changed)
            assert result.returncode == 1 and f'call={call} {label}' in result.stderr, result

        # Withhold N or b_first_frame_ at a later initialization IN. The
        # injected defaults must change the next OUT, not the preceding S1b.
        for offset, default in ((1, struct.pack('<i', 1)), (0, b'\x01')):
            call = damage(normal, changed, 5, 1, offset, lambda _: default,
                          lambda p: p[0] == 0 and struct.unpack_from('<i', p, 1)[0] > 1)
            result = replay(args.binary, plin, args.config, changed)
            assert result.returncode == 1 and f'call={call + 1} S3a' in result.stderr, result


if __name__ == '__main__':
    main()
