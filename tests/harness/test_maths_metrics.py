import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'eval'))
from maths_metrics import base_pose, evaluate
from rpe_seconds import Pose, Trajectory
sys.path.pop(0)


class MathsTests(unittest.TestCase):
    def test_axis_and_timestamp(self):
        h = math.sqrt(.5)
        p = Pose(1617800346113942528, (1, 2, 3), (h, h, 0, 0))
        base = base_pose(p)
        self.assertEqual((base.ns, base.orientation), (p.ns, p.orientation))
        for got, want in zip(base.position, (1.013, 2.106, 2.988)):
            self.assertAlmostEqual(got, want)

    def test_rotating_body_and_late_reference(self):
        imu, ref = [], []
        for k in range(51):
            yaw = .1*k
            q = (math.cos(yaw/2), 0, 0, math.sin(yaw/2))
            t = 1617800346113942528 + k*100_000_000
            c, s = math.cos(yaw), math.sin(yaw)
            imu.append(Pose(t, (k, s, 0.), q))
            if k >= 2:
                ref.append(Pose(t, (k + .013*c + .012*s, s + .013*s - .012*c, -.106), q))
        r = evaluate(Trajectory(ref), Trajectory(imu))
        self.assertEqual(r['ate_pairs'], 49)
        self.assertAlmostEqual(r['ate_rmse_m'], 0.)
        self.assertEqual(r['rpe_1s']['pairs'], 39)
        self.assertEqual(r['rpe_10m']['pairs'], 4)
        for key in ('rpe_1s', 'rpe_10m'):
            self.assertAlmostEqual(r[key]['translation_rmse_m'], 0.)
            self.assertAlmostEqual(r[key]['rotation_rmse_deg'], 0.)

    def test_known_error(self):
        t = [k*100_000_000 for k in range(31)]
        ref = Trajectory(Pose(ns, (k*1.1, 0, 0), (1, 0, 0, 0)) for k, ns in enumerate(t))
        imu = Trajectory(Pose(ns, (k, 0, 0), (1, 0, 0, 0)) for k, ns in enumerate(t))
        r = evaluate(ref, imu)
        self.assertIsNone(r['ate_rmse_m'])  # collinear
        self.assertAlmostEqual(r['rpe_1s']['translation_rmse_m'], 1.)
        self.assertAlmostEqual(r['rpe_10m']['translation_rmse_m'], 1.)

    def test_rotation_in_degrees(self):
        ref, imu = [], []
        for k in range(31):
            t = k * 100_000_000
            angle = math.radians(k) / 2
            ref.append(Pose(t, (k, 0, 0), (math.cos(angle), 0, 0, math.sin(angle))))
            imu.append(Pose(t, (k, 0, 0), (1, 0, 0, 0)))
        r = evaluate(Trajectory(ref), Trajectory(imu))
        for key in ('rpe_1s', 'rpe_10m'):
            self.assertAlmostEqual(r[key]['rotation_rmse_deg'], 10.)

    def test_no_overlap(self):
        def track(start):
            return Trajectory(Pose(start + k*100_000_000, (k, 0, 0), (1, 0, 0, 0))
                              for k in range(20))
        r = evaluate(track(0), track(5_000_000_000))
        self.assertEqual(r['ate_pairs'], 0)
        self.assertIsNone(r['ate_rmse_m'])
        for key in ('rpe_1s', 'rpe_10m'):
            self.assertEqual(r[key]['pairs'], 0)
            self.assertIsNone(r[key]['translation_rmse_m'])

    def test_short_track(self):
        t = Trajectory(Pose(k*100_000_000, (k, k*k, 0), (1, 0, 0, 0)) for k in range(3))
        r = evaluate(t, t)
        self.assertAlmostEqual(r['ate_rmse_m'], 0.)
        for key in ('rpe_1s', 'rpe_10m'):
            self.assertEqual(r[key]['pairs'], 0)
            self.assertTrue(r[key]['reason'])


if __name__ == '__main__':
    unittest.main()
