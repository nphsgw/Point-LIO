#!/usr/bin/env python3
"""Measure one-second relative pose error from TUM or Newer College poses."""
import argparse
from bisect import bisect_left
import csv
from dataclasses import dataclass
from decimal import Decimal
import json
import math
from pathlib import Path


SECOND_NS = 1_000_000_000


@dataclass(frozen=True)
class Pose:
    ns: int
    position: tuple
    orientation: tuple  # w, x, y, z


def normalize(q):
    scale = math.hypot(*q)
    if not math.isfinite(scale) or scale == 0:
        raise ValueError('pose quaternion must be finite and nonzero')
    return tuple(x / scale for x in q)


def subtract(a, b):
    return tuple(x - y for x, y in zip(a, b))


def conjugate(q):
    w, x, y, z = q
    return (w, -x, -y, -z)


def compose(a, b):
    w, x, y, z = a
    s, i, j, k = b
    return (
        w*s - x*i - y*j - z*k,
        w*i + x*s + y*k - z*j,
        w*j - x*k + y*s + z*i,
        w*k + x*j - y*i + z*s,
    )


def interpolate(a, b, fraction):
    dot = sum(x * y for x, y in zip(a, b))
    if dot < 0:
        b = tuple(-x for x in b)
        dot = -dot
    if dot >= 1 - 1e-15:
        return normalize(tuple(x + fraction * (y - x) for x, y in zip(a, b)))
    angle = math.acos(dot)
    scale = math.sin(angle)
    left = math.sin((1 - fraction) * angle) / scale
    right = math.sin(fraction * angle) / scale
    return normalize(tuple(left*x + right*y for x, y in zip(a, b)))


class Trajectory:
    def __init__(self, poses):
        self.poses = [Pose(p.ns, p.position, normalize(p.orientation)) for p in poses]
        self.times = [p.ns for p in self.poses]
        if not self.times or any(a >= b for a, b in zip(self.times, self.times[1:])):
            raise ValueError('pose timestamps must be strictly increasing and nonempty')
        if not all(math.isfinite(x) for pose in self.poses for x in pose.position):
            raise ValueError('pose positions must be finite')

    def at(self, ns):
        index = bisect_left(self.times, ns)
        if index < len(self.poses) and self.times[index] == ns:
            return self.poses[index]
        if not 0 < index < len(self.poses):
            raise ValueError('timestamp outside trajectory')
        left, right = self.poses[index - 1:index + 1]
        fraction = (ns - left.ns) / (right.ns - left.ns)
        return Pose(ns, tuple(a + fraction * (b - a) for a, b in zip(left.position, right.position)),
                    interpolate(left.orientation, right.orientation, fraction))


def relative(start, end):
    inverse = conjugate(start.orientation)
    local_translation = compose(compose(inverse, (0, *subtract(end.position, start.position))),
                                start.orientation)[1:]
    return local_translation, compose(inverse, end.orientation)


def rpe_one_second(reference, estimate, *, flatwall=False):
    gaps = []
    if flatwall:
        gaps = [(a, b) for a, b in zip(reference.times, reference.times[1:])
                if b - a > 100_000_000]
    excluded = 0
    start_ns = max(reference.times[0], estimate.times[0])
    end_ns = min(reference.times[-1], estimate.times[-1])
    translations, rotations = [], []
    for pose in estimate.poses:
        end = pose.ns + SECOND_NS
        if pose.ns < start_ns or end > end_ns:
            continue
        if any(pose.ns < right and end > left for left, right in gaps):
            excluded += 1
            continue
        p_ref, q_ref = relative(reference.at(pose.ns), reference.at(end))
        p_est, q_est = relative(pose, estimate.at(end))
        translations.append(math.hypot(*subtract(p_ref, p_est)) ** 2)
        delta = compose(conjugate(q_ref), q_est)
        angle = 2 * math.atan2(math.hypot(*delta[1:]), abs(delta[0]))
        rotations.append(math.degrees(angle) ** 2)
    count = len(translations)
    if flatwall and not count:
        return dict(pairs=0, excluded_pairs=excluded, reference_gaps=len(gaps),
                    translation_rmse_m=None, rotation_rmse_deg=None,
                    reason='no continuous 1 s pairs')
    if count == 0:
        raise ValueError('no complete 1 s pairs within the shared time interval')
    return {
        'pairs': count,
        **(dict(excluded_pairs=excluded, reference_gaps=len(gaps)) if flatwall else {}),
        'translation_rmse_m': math.sqrt(math.fsum(translations) / count),
        'rotation_rmse_deg': math.sqrt(math.fsum(rotations) / count),
    }


def read_trajectory(path, ncd=False):
    poses = []
    with path.open() as stream:
        lines = (line.strip() for line in stream)
        lines = (line for line in lines if line and not line.startswith('#'))
        rows = csv.reader(lines) if ncd else (line.split() for line in lines)
        for row in rows:
            if ncd:
                sec, nsec, *values = row
                ns = int(sec) * SECOND_NS + int(nsec)
            else:
                seconds, *values = row
                ns = round(Decimal(seconds) * SECOND_NS)
            x, y, z, qx, qy, qz, qw = map(float, values)
            poses.append(Pose(ns, (x, y, z), (qw, qx, qy, qz)))
    return Trajectory(poses)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('reference', type=Path)
    parser.add_argument('estimate', type=Path)
    parser.add_argument('--reference-ncd', action='store_true', help='reference uses Newer College CSV')
    args = parser.parse_args()
    try:
        reference = read_trajectory(args.reference, args.reference_ncd)
        estimate = read_trajectory(args.estimate)
        print(json.dumps(rpe_one_second(reference, estimate), allow_nan=False))
    except (OSError, ValueError, ArithmeticError) as error:
        parser.exit(1, f'RPE: {error}\n')


if __name__ == '__main__':
    main()
