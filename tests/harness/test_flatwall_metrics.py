import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'eval'))
from flatwall_metrics import Pose, Trajectory, evaluate, lidar_pose, rpe_one_second
sys.path.pop(0)


def track(times):
    return Trajectory(Pose(t, (t / 1e9, 0., 0.), (1., 0., 0., 0.)) for t in times)


class FlatwallTests(unittest.TestCase):
    def test_gap_boundaries(self):
        step = 100_000_000
        first = [k * step for k in range(11)]
        second = [t + 11 * step + 1 for t in first]
        ref = track(first + second)
        est = track(first + [10 * step + 1] + second)
        result = rpe_one_second(ref, est, flatwall=True)
        self.assertEqual(result['reference_gaps'], 1)
        self.assertEqual(result['pairs'], 2)
        self.assertEqual(result['excluded_pairs'], 11)
        self.assertAlmostEqual(result['translation_rmse_m'], 0.)
        self.assertEqual(rpe_one_second(ref, est)['pairs'], 13)

    def test_crossing_only(self):
        t = track([0, 1_000_000_000])
        result = evaluate(t, t)
        self.assertEqual(result['rpe_1s']['pairs'], 0)
        self.assertEqual(result['rpe_1s']['excluded_pairs'], 1)
        self.assertIsNone(result['rpe_1s']['rotation_rmse_deg'])
        self.assertIsNone(result['ate_rmse_m'])

    def test_rotating_imu(self):
        imu, ref = [], []
        for k in range(21):
            t = k * 100_000_000
            yaw = k * .1
            q = (math.cos(yaw/2), 0, 0, math.sin(yaw/2))
            imu.append(Pose(t, (0, 0, 0), q))
            c, s = math.cos(yaw), math.sin(yaw)
            ref.append(Pose(t, (.04165*c - .02326*s, .04165*s + .02326*c, -.0284), q))
        self.assertEqual(lidar_pose(imu[5]).ns, ref[5].ns)
        result = evaluate(Trajectory(ref), Trajectory(imu))
        self.assertEqual(result['ate_pairs'], 21)
        self.assertAlmostEqual(result['ate_rmse_m'], 0.)
        self.assertEqual(result['rpe_1s']['pairs'], 11)
        self.assertAlmostEqual(result['rpe_1s']['translation_rmse_m'], 0.)
        self.assertEqual(result['rpe_10m']['status'], 'N/A')


if __name__ == '__main__':
    unittest.main()
