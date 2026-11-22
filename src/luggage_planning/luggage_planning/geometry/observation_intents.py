"""Fixed observation eye proposals and local seed hints, never motion admission."""
import copy
import numpy as np

def intent_pool(baseline, corners, axes):
    """Fixed sampling fractions; no added motion, safety margin or completeness."""
    from luggage_planning.geometry.container_aim_utils import look_at_quaternion

    center = corners.mean(axis=0)
    normal, lateral, up = axes
    point = baseline.pose.position
    distance = float((np.array([point.x, point.y, point.z])-center)@normal)
    if not np.isfinite(distance) or distance <= 0:
        raise ValueError('STARTUP_VIEW_BASELINE_NOT_OUTSIDE_APERTURE')
    width = float(np.ptp((corners-center)@lateral))
    result = [('baseline', copy.deepcopy(baseline))]
    for name, offset in [('half_center_center_aim', 0.), ('half_plus_center_aim', .25),
                         ('half_minus_center_aim', -.25)]:
        eye = center+normal*distance/2+lateral*width*offset
        pose = copy.deepcopy(baseline)
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float, eye)
        quaternion = look_at_quaternion(eye, center, up=up.tolist())
        (pose.pose.orientation.x, pose.pose.orientation.y,
         pose.pose.orientation.z, pose.pose.orientation.w) = map(float, quaternion)
        result.append((name, pose))
    return result


def refine(model, joint_names, measured, pose):
    p, q = pose.pose.position, pose.pose.orientation
    return model.refine_seed(joint_names, measured, (p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
