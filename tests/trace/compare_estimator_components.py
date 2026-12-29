#!/usr/bin/env python3
"""Check the layout and literal B-to-B reproduction of S6/S7 component fixtures."""
import argparse
import math
import struct
from pathlib import Path


IMU_CASES = tuple(f'imu-{i}' for i in range(5))
LIDAR_ROWS = {'lidar-0': 0, 'lidar-29': 29, 'lidar-30': 30}
CASES = (*IMU_CASES, *LIDAR_ROWS)
STATE_SIZE = 42 * 8
COVARIANCE_SIZE = 30 * 30 * 8


def decode(name, data):
    if name in IMU_CASES:
        if len(data) != 6 + 6 * 8 + STATE_SIZE + COVARIANCE_SIZE:
            raise ValueError('IMU record length differs')
        saturation = data[:54:9]
        residual = b''.join(data[offset + 1:offset + 9] for offset in range(0, 54, 9))
        if any(value > 1 for value in saturation):
            raise ValueError('invalid saturation flag')
        fields = {'saturation': saturation, 'residual': residual,
                  'state': data[54:54 + STATE_SIZE], 'covariance': data[54 + STATE_SIZE:]}
    else:
        rows = LIDAR_ROWS[name]
        offset = 2 + STATE_SIZE + COVARIANCE_SIZE
        if len(data) != offset + 8 + rows * (8 + 12 * 8):
            raise ValueError('LiDAR record length differs')
        branch = 2 if rows == 0 else int(rows >= 30)
        if tuple(data[:2]) != (int(rows != 0), branch):
            raise ValueError('valid or branch differs from the fixture input')
        jacobian_count_at = offset + 4 + rows * 8
        if (struct.unpack_from('<I', data, offset)[0] != rows
                or struct.unpack_from('<I', data, jacobian_count_at)[0] != rows):
            raise ValueError('LiDAR row count differs from the fixture input')
        fields = {'branch': data[:2], 'state': data[2:2 + STATE_SIZE],
                  'covariance': data[2 + STATE_SIZE:offset],
                  'residual': data[offset + 4:jacobian_count_at],
                  'Jacobian': data[jacobian_count_at + 4:]}
    for field, raw in fields.items():
        if field not in ('saturation', 'branch') and any(
                not math.isfinite(value) for (value,) in struct.iter_unpack('<d', raw)):
            raise ValueError(f'{field}: non-finite value')
    return fields


def compare(reference, candidate):
    for field, raw in reference.items():
        if candidate[field] != raw:
            raise ValueError(f'{field} differs')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('reference', type=Path)
    parser.add_argument('candidate', type=Path)
    args = parser.parse_args()
    for name in CASES:
        filename = f'{name}.bin'
        try:
            reference = decode(name, (args.reference / filename).read_bytes())
            candidate = decode(name, (args.candidate / filename).read_bytes())
        except (OSError, ValueError) as error:
            parser.exit(2, f'{name}: {error}\n')
        try:
            compare(reference, candidate)
        except ValueError as error:
            parser.exit(1, f'FAIL {name}: {error}\n')
        print(f'PASS {name}')


if __name__ == '__main__':
    main()
