"""Compare a raw Point-LIO IMU trajectory to flatwall LiDAR ground truth."""
import argparse
import json
from pathlib import Path
import sys

import evo
from evo.core import sync

sys.path.insert(0, str(Path(__file__).resolve().parent))
from rpe_seconds import Pose, Trajectory, read_trajectory, rpe_one_second
from phase4_poses import associate, ate, shift_origin
sys.path.pop(0)


def lidar_pose(pose):
    return shift_origin(pose, (0.04165, 0.02326, -0.0284))


def evaluate(reference, imu):
    lidar = Trajectory(lidar_pose(p) for p in imu.poses)
    result = dict(evo=evo.__version__, time_offset_s=0,
                  rpe_1s=rpe_one_second(reference, lidar, flatwall=True),
                  rpe_10m=dict(status='N/A', reason='reference shorter than 10 m'),
                  ate_rmse_m=None, ate_pairs=0)
    try:
        result.update(ate(*associate(reference, lidar)))
    except sync.SyncException as error:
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
