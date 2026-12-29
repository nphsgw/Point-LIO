import argparse
from pathlib import Path
import struct
import sys
import unittest

from compare_estimator_components import CASES, decode, compare


def imu_record(mask=0, residual=0.0):
    return struct.pack('<Bd', mask, residual) + bytes(5 * 9 + (42 + 900) * 8)


class EstimatorComponentTests(unittest.TestCase):
    def test_reports_discrete_and_numeric_mismatches(self):
        expected = decode('imu-0', imu_record())
        compare(expected, expected)
        with self.assertRaisesRegex(ValueError, 'saturation'):
            compare(expected, decode('imu-0', imu_record(mask=1)))
        with self.assertRaisesRegex(ValueError, 'residual'):
            compare(expected, decode('imu-0', imu_record(residual=1e-9)))

    def test_rejects_nonfinite_and_wrong_shapes(self):
        with self.assertRaisesRegex(ValueError, 'non-finite'):
            decode('imu-0', imu_record(residual=float('nan')))
        with self.assertRaisesRegex(ValueError, 'length'):
            decode('imu-0', imu_record()[:-1])
        with self.assertRaisesRegex(ValueError, 'row count'):
            decode('lidar-0', bytes([0, 2]) + bytes(7536) + struct.pack('<II', 0, 1))

    def test_uses_the_reference_filename_for_the_expected_count(self):
        row_count = 29
        payload = bytes([1, 0]) + bytes(7536) + struct.pack('<I', row_count) + bytes(row_count * 8)
        payload += struct.pack('<I', row_count) + bytes(row_count * 96)
        self.assertIn('Jacobian', decode('lidar-29', payload))
        with self.assertRaisesRegex(ValueError, 'length'):
            decode('lidar-30', payload)


def check_real_controls(directory):
    for name in CASES:
        original = (directory / f'{name}.bin').read_bytes()
        expected = decode(name, original)
        compare(expected, expected)
        if name.startswith('imu'):
            changed = bytearray(original)
            changed[0] ^= 1  # Flip one saturation bit without changing record shape.
            try:
                compare(expected, decode(name, changed))
            except ValueError as error:
                assert str(error) == 'saturation differs', error
            else:
                raise AssertionError(f'{name}: saturation mutation was accepted')
            state_start = 54
            residual_offsets = range(1, state_start, 9)
            fields = [('residual', offset) for offset in residual_offsets]
        else:
            state_start = 2
            count = int(name.split('-')[1])
            residual_start = state_start + (42 + 900) * 8 + 4
            jacobian_start = residual_start + count * 8 + 4
            fields = [('residual', residual_start + 8*i) for i in range(count)]
            fields.extend(('Jacobian', jacobian_start + 8*i) for i in range(12*count))
        fields.extend(('state', state_start + 8*i) for i in range(42))
        fields.extend(('covariance', state_start + 8*(42+i)) for i in range(900))
        changed = bytearray(original)
        field, offset = max(fields, key=lambda entry: abs(struct.unpack_from('<d', original, entry[1])[0]))
        value, = struct.unpack_from('<d', original, offset)
        perturbation = abs(value) * 1e-9
        assert perturbation > 0, name
        struct.pack_into('<d', changed, offset, value + perturbation)
        try:
            compare(expected, decode(name, changed))
        except ValueError as error:
            assert str(error) == f'{field} differs', error
        else:
            raise AssertionError(f'{name}: numeric mutation was accepted')
        print(f'PASS {name}: B identity and fixed mutation controls')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument('--artifacts', type=Path)
    args, rest = parser.parse_known_args()
    if args.artifacts is not None:
        check_real_controls(args.artifacts)
    unittest.main(argv=[sys.argv[0], *rest])
