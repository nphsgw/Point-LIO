"""Compare raw Point-LIO IMU poses with maths-hard Base poses."""
import argparse
import json
from pathlib import Path
import sys

import evo
from evo.core import metrics, sync
from evo.core.filters import FilterException
from evo.core.units import Unit

sys.path.insert(0, str(Path(__file__).resolve().parent))
from phase4_poses import associate, ate, shift_origin
from rpe_seconds import SECOND_NS, Trajectory, read_trajectory, rpe_one_second
sys.path.pop(0)


def base_pose(pose):
    # T_world_base = T_world_imu * T_imu_base (translations in metres).
    return shift_origin(pose, (0.013, -0.012, -0.106))


def missing(reason):
    return dict(pairs=0, translation_rmse_m=None, rotation_rmse_deg=None, reason=reason)


def distance_error(ref, est):
    result = {}
    for key, relation in [('translation_rmse_m', metrics.PoseRelation.translation_part),
                          ('rotation_rmse_deg', metrics.PoseRelation.rotation_angle_deg)]:
        metric = metrics.RPE(relation, delta=10, delta_unit=Unit.meters,
                             all_pairs=False, pairs_from_reference=False)
        try:
            metric.process_data((ref, est))
        except (FilterException, metrics.MetricsException) as error:
            return missing(str(error))
        result[key] = metric.get_statistic(metrics.StatisticsType.rmse)
        result['pairs'] = len(metric.error)
    return result


def evaluate(reference, imu):
    base = Trajectory(base_pose(p) for p in imu.poses)
    start = max(reference.times[0], base.times[0])
    end = min(reference.times[-1], base.times[-1])
    seconds = (rpe_one_second(reference, base)
               if any(start <= t <= end - SECOND_NS for t in base.times)
               else missing('no complete 1 s pairs'))
    result = dict(evo=evo.__version__, time_offset_s=0, rpe_1s=seconds)
    try:
        ref, est = associate(reference, base)
    except sync.SyncException as error:
        result.update(ate_pairs=0, ate_rmse_m=None, ate_reason=str(error),
                      rpe_10m=missing(str(error)))
    else:
        # ATE alignment mutates est. Compute relative errors first.
        result['rpe_10m'] = distance_error(ref, est)
        result.update(ate(ref, est))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('reference', type=Path, help='gt_state_hard.csv (sec,nsec,...)')
    parser.add_argument('estimate', type=Path, help='unmodified traj.tum')
    args = parser.parse_args()
    result = evaluate(read_trajectory(args.reference, ncd=True), read_trajectory(args.estimate))
    print(json.dumps(result, allow_nan=False))


if __name__ == '__main__':
    main()
