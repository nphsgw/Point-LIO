"""Frame changes and evo association for phase 4 accuracy reports."""
from evo.core import metrics, sync
from evo.core.geometry import GeometryException
from evo.core.trajectory import PoseTrajectory3D
import numpy as np

from rpe_seconds import Pose, compose, conjugate


def shift_origin(pose, translation):
    q = pose.orientation
    offset = compose(compose(q, (0, *translation)), conjugate(q))[1:]
    return Pose(pose.ns, tuple(x + d for x, d in zip(pose.position, offset)), q)


def evo_trajectory(track):
    return PoseTrajectory3D(
        positions_xyz=np.array([p.position for p in track.poses], dtype=float),
        orientations_quat_wxyz=np.array([p.orientation for p in track.poses], dtype=float),
        timestamps=np.array(track.times) / 1e9)


def associate(reference, estimate):
    return sync.associate_trajectories(evo_trajectory(reference), evo_trajectory(estimate))


def ate(ref, est):
    result = dict(ate_rmse_m=None, ate_pairs=ref.num_poses)
    try:
        if ref.num_poses < 3:
            result['ate_reason'] = 'fewer than three associated poses'
            return result
        est.align(ref, correct_scale=False)
        ape = metrics.APE(metrics.PoseRelation.translation_part)
        ape.process_data((ref, est))
        result['ate_rmse_m'] = ape.get_statistic(metrics.StatisticsType.rmse)
    except (metrics.MetricsException, GeometryException) as error:
        result['ate_reason'] = str(error)
    return result
