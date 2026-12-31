"""Boundary tests for J5(c) and J6, docs/metrics-preregistration.md."""
import math
import unittest

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "eval"))
import l3  # noqa: E402


class Limits(unittest.TestCase):
    def test_jump(self):
        origin = (0, 0, 0)
        self.assertFalse(l3.jump([origin, (6, 8, 0), (12, 16, 0)]))
        self.assertTrue(l3.jump([origin, (0, 0, math.nextafter(10., math.inf))]))
        self.assertTrue(l3.jump([origin, origin, (0, 11, 0)]))

    def test_each_run(self):
        # max=3, min=2, limit=4 exactly.
        b = [2., 2., 2.5, 3., 3.]
        self.assertTrue(l3.noninferior(b, [4.] * 10))
        self.assertFalse(l3.noninferior(b, [2.] * 9 + [math.nextafter(4., math.inf)]))
        self.assertFalse(l3.noninferior(b, [5.] + [2.] * 9))

    def test_incomplete(self):
        for b, c in [([1.] * 4, [1.] * 10), ([1.] * 5, [1.] * 9),
                     ([float("nan")] * 5, [1.] * 10), ([1.] * 5, [math.inf] * 10)]:
            with self.assertRaises(ValueError):
                l3.noninferior(b, c)
        with self.assertRaises(ValueError):
            l3.jump([])


if __name__ == '__main__':
    unittest.main()
