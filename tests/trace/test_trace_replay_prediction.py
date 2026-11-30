"""Check isolated group and IMU prediction replay against full B traces."""
import argparse
import os
from pathlib import Path
import struct
import subprocess
import tempfile

from test_trace_replay_frontend import damage
from test_trace_replay import records


def replay(binary, plin, config, trace):
    return subprocess.run([binary, plin, config, trace, '--through-s6'],
                          capture_output=True, text=True,
                          env={**os.environ, 'OMP_NUM_THREADS': '1'})


def forwarded_covariance_prediction(trace):
    with trace.open('rb') as stream:
        thinned = False
        for stage, kind, _, _, _, size in records(stream):
            if kind != 2:
                continue
            if stage == 13:
                thinned = stream.read(1) == b'\0'
            elif stage in (10, 11):
                thinned = False
            elif stage == 12 and thinned:
                return stream.read(size)
    raise AssertionError('no S4g following a thinned covariance')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('binary', type=Path)
    parser.add_argument('fixtures', type=Path)
    parser.add_argument('config', type=Path)
    args = parser.parse_args()
    plin = args.fixtures / 'synthetic.plin'
    thinned = args.fixtures / 'full-thin/trace.bin'
    for input_path, trace, imu_calls, probe_imu, probe_group in (
        (plin, thinned, 229, 205, 6340),
        (plin, args.fixtures / 'full-no-thin/trace.bin', 229, 0, 0),
        (args.fixtures / 'repeated-imu.plin', args.fixtures / 'repeated-full/trace.bin', 397, 0, 0),
    ):
        result = replay(args.binary, input_path, args.config, trace)
        assert result.returncode == 0, result.stderr
        summary = (f'S0=6966 S4i={imu_calls - probe_imu} S5=229 S6=229 '
                   f'S4g={6966 - probe_group} matched with recorded inputs')
        probe = f'S4i={probe_imu} S4g={probe_group} checked with covariance probe and recorded hash/flag'
        assert result.stdout.strip().splitlines()[-2:] == [summary, probe], result.stdout
        print(summary, probe, sep='\n')

    with tempfile.TemporaryDirectory(prefix='trace-replay-prediction-') as directory:
        changed = Path(directory) / 'trace.bin'
        for stage, label, offset in ((8, 'S0', 24), (9, 'S4i', 16), (10, 'S5', 368),
                                     (11, 'S6', 0), (11, 'S6', 6), (12, 'S4g', 360)):
            call = damage(thinned, changed, stage, 2, offset,
                          lambda payload: bytes((payload[offset] ^ 1,)))
            result = replay(args.binary, plin, args.config, changed)
            assert result.returncode == 1 and f'call={call} {label}: replayed payload differs' in result.stderr, result

        # With P absent from S7 OUT, keep checking its hash and nonfinite flag
        # against the next state-only prediction.
        target = forwarded_covariance_prediction(thinned)
        for offset in (360, len(target) - 1):
            call = damage(thinned, changed, 12, 2, offset,
                          lambda payload: bytes((payload[offset] ^ 1,)), lambda payload: payload == target)
            result = replay(args.binary, plin, args.config, changed)
            assert result.returncode == 1 and f'call={call} S4g: replayed payload differs' in result.stderr, result

        # Only the first S0 overwrites time_update_last. Withhold the recorded
        # value from a later S0, where the queue logic must preserve it bitwise.
        call = damage(thinned, changed, 8, 1, 25, lambda _: struct.pack('<d', 0.0),
                      lambda payload: payload[0] == 0 and struct.unpack_from('<d', payload, 25)[0] != 0)
        result = replay(args.binary, plin, args.config, changed)
        assert result.returncode == 1 and f'call={call + 1} S0: replayed payload differs' in result.stderr, result

        # A recorded S5 must still satisfy its own positive dt_cov precondition.
        call = damage(thinned, changed, 10, 1, 7228, lambda payload: payload[7220:7228])
        result = replay(args.binary, plin, args.config, changed)
        assert result.returncode == 1 and f'call={call} S5: recorded S5 does not predict covariance' in result.stderr, result


if __name__ == '__main__':
    main()
