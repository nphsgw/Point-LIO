"""Compare a raw Point-LIO IMU trajectory to flatwall LiDAR ground truth."""
import argparse
import json
from pathlib import Path
import sys

import evo
from evo.core import metrics, sync
from evo.core.geometry import GeometryException
from evo.core.trajectory import PoseTrajectory3D
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from rpe_seconds import Pose, Trajectory, compose, conjugate, read_trajectory, rpe_one_second
sys.path.pop(0)


def lidar_pose(pose):
    q = pose.orientation
    offset = compose(compose(q, (0, 0.04165, 0.02326, -0.0284)), conjugate(q))[1:]
    return Pose(pose.ns, tuple(x + d for x, d in zip(pose.position, offset)), q)


def evo_trajectory(track):
    return PoseTrajectory3D(
        positions_xyz=np.array([p.position for p in track.poses], dtype=float),
        orientations_quat_wxyz=np.array([p.orientation for p in track.poses], dtype=float),
        timestamps=np.array(track.times) / 1e9)


def evaluate(reference, imu):
    lidar = Trajectory(lidar_pose(p) for p in imu.poses)
    result = dict(evo=evo.__version__, time_offset_s=0,
                  rpe_1s=rpe_one_second(reference, lidar, flatwall=True),
                  rpe_10m=dict(status='N/A', reason='reference shorter than 10 m'),
                  ate_rmse_m=None, ate_pairs=0)
    try:
        ref, est = sync.associate_trajectories(evo_trajectory(reference), evo_trajectory(lidar))
        result['ate_pairs'] = ref.num_poses
        if ref.num_poses < 3:
            result['ate_reason'] = 'fewer than three associated poses'
            return result
        est.align(ref, correct_scale=False)
        ape = metrics.APE(metrics.PoseRelation.translation_part)
        ape.process_data((ref, est))
        result['ate_rmse_m'] = ape.get_statistic(metrics.StatisticsType.rmse)
    except (sync.SyncException, metrics.MetricsException, GeometryException) as error:
        result['ate_reason'] = str(error)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('reference', type=Path)
    parser.add_argument('estimate', type=Path)
    args = parser.parse_args()
    result = evaluate(read_trajectory(args.reference), read_trajectory(args.estimate))
    print(json.dumps(result, allow_nan=False))


if __name__ == '__main__':
    main()
