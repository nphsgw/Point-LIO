"""S9 J4, using a B inlet for every candidate (not a free-running trajectory)."""
import math
import unittest
from event_s9 import check


class Output(unittest.TestCase):
    def test_quaternion_limit(self):
        b = [0.] * 6 + [1.]
        c = b.copy()
        c[3] = 2**-47
        check(b, c)
        c[3] = math.nextafter(c[3], math.inf)
        with self.assertRaises(ValueError):
            check(b, c)

    def test_registered(self):
        b = [1., 2., 3., .5, .5, .5, .5]
        check(b, b)
        check(b, b[:3] + [-v for v in b[3:]])
        for i in range(7):
            for bad in [math.nan, math.inf, b[i] * (1 + 1e-9)]:
                c = b.copy()
                c[i] = bad
                with self.assertRaises(ValueError):
                    check(b, c)
        b[0] = -0.
        with self.assertRaises(ValueError):
            check(b, [0.] + b[1:])


if __name__ == '__main__':
    unittest.main()
