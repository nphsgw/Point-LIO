import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'eval'))
from rpe_seconds import Pose, Trajectory, rpe_one_second


class RpeOneSecondTests(unittest.TestCase):
    def make_trajectory(self, times, position, orientation=lambda _: (1, 0, 0, 0)):
        return Trajectory([
            Pose(round(seconds * 1_000_000_000), position(seconds), orientation(seconds))
            for seconds in times
        ])

    def test_irregular_sampling_uses_elapsed_time(self):
        reference = self.make_trajectory((0, .4, 1.25, 2.5), lambda t: (t, 0, 0))
        estimate = self.make_trajectory((.2, .35, .8, 1.6, 2.05), lambda t: (1.5 * t + 4, 0, 0))
        result = rpe_one_second(reference, estimate)
        self.assertEqual(result['pairs'], 3)
        self.assertAlmostEqual(result['translation_rmse_m'], .5)
        self.assertAlmostEqual(result['rotation_rmse_deg'], 0)

    def test_rotation_error_and_antipodal_quaternions(self):
        reference = self.make_trajectory((0, 1, 2), lambda _: (0, 0, 0))

        def rotation(seconds):
            half_angle = math.radians(15 * seconds)
            sign = -1 if seconds == 1.4 else 1
            return (sign * math.cos(half_angle), 0, 0, sign * math.sin(half_angle))

        estimate = self.make_trajectory((0, .5, 1.4, 2), lambda _: (0, 0, 0), rotation)
        result = rpe_one_second(reference, estimate)
        self.assertEqual(result['pairs'], 2)
        self.assertAlmostEqual(result['rotation_rmse_deg'], 30)

    def test_global_rigid_transform_does_not_change_relative_error(self):
        reference = self.make_trajectory((0, 1, 2), lambda t: (t, 0, 0))
        estimate = self.make_trajectory(
            (0, 1, 2), lambda t: (4, 10 + t, 0), lambda _: (math.sqrt(.5), 0, 0, math.sqrt(.5))
        )
        result = rpe_one_second(reference, estimate)
        self.assertAlmostEqual(result['translation_rmse_m'], 0)
        self.assertAlmostEqual(result['rotation_rmse_deg'], 0)

    def test_no_complete_pair_is_an_error(self):
        trajectory = self.make_trajectory((0, .5), lambda _: (0, 0, 0))
        with self.assertRaisesRegex(ValueError, 'complete 1 s pairs'):
            rpe_one_second(trajectory, trajectory)


if __name__ == '__main__':
    unittest.main()
