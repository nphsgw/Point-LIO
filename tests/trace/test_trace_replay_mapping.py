"""Check LiDAR update, map insertion, odometry, and covariance replay."""
import argparse
import os
from pathlib import Path
import subprocess
import tempfile

from test_trace_replay_frontend import damage
from test_trace_replay_prediction import forwarded_covariance_prediction


def replay(binary, plin, config, trace):
    return subprocess.run([binary, plin, config, trace, '--through-s9'],
                          capture_output=True, text=True,
                          env={**os.environ, 'OMP_NUM_THREADS': '1'})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('binary', type=Path)
    parser.add_argument('fixtures', type=Path)
    parser.add_argument('config', type=Path)
    args = parser.parse_args()
    plin = args.fixtures / 'synthetic.plin'
    thinned = args.fixtures / 'full-thin/trace.bin'
    for trace, config, s7, sampled, s4i, s4g, inserted in (
        (thinned, args.config, 6966, 421, 205, 6340, 11),
        (args.fixtures / 'full-no-thin/trace.bin', args.config, 6966, 6966, 0, 0, 11),
        (args.fixtures / 'coarse-full/trace.bin', args.fixtures / 'coarse.yaml', 44, 44, 0, 0, 0),
    ):
        result = replay(args.binary, plin, config, trace)
        assert result.returncode == 0, result.stderr
        summary = f'S7={s7} S8 IN=11 S8 OUT={inserted} S9=11 matched'
        covariance = (f'S7 with recorded covariance={sampled} '
                      f'S4i={s4i} S4g={s4g} S7={s7 - sampled} matched with chained covariance')
        assert result.stdout.strip().splitlines()[-2:] == [summary, covariance], result.stdout
        print(summary, covariance, sep='\n')

    with tempfile.TemporaryDirectory(prefix='trace-replay-mapping-') as directory:
        changed = Path(directory) / 'trace.bin'
        following_prediction = forwarded_covariance_prediction(thinned)
        for stage, label, kind, offset, condition in (
            (13, 'S7', 1, 7242, lambda p: p[20] == 1 and len(p) == 7250),  # first group map hash
            (13, 'S7', 2, 3, lambda p: p[1] == 1),  # effective point count
            (13, 'S7', 2, -10, lambda p: p[0] == 0),  # thinned covariance hash
            (12, 'S4g', 2, 360, lambda p: p == following_prediction),
            (14, 'S9', 3, 24, lambda p: True),  # position
            (15, 'S8', 1, 13, lambda p: p[0] == 1),  # input neighbor hash
            (15, 'S8', 2, 4, lambda p: int.from_bytes(p[:4], 'little') > 0),  # insertion index
        ):
            def flip(payload):
                return bytes((payload[offset] ^ 1,))

            call = damage(thinned, changed, stage, kind, offset, flip, condition)
            result = replay(args.binary, plin, args.config, changed)
            assert result.returncode == 1 and f'call={call} {label}:' in result.stderr, result

        # A normal terminal cannot turn a zero-point BL-017 frame into a
        # processing frame. Reject the S2b output before preparing S0/S7.
        call = damage(args.fixtures / 'bl017-full/trace.bin', changed, 255, 3, 0, lambda _: b'\0',
                      lambda p: p[0] == 1)
        result = replay(args.binary, args.fixtures / 'bl017.plin', args.config, changed)
        assert (result.returncode == 1 and
                f'call={call - 1} S2b: empty S2b output requires BL-017 stop before S0' in result.stderr), result


if __name__ == '__main__':
    main()
