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


def entry_intent_pool(baseline, corners, axes, *, include_inverted_roll=False):
    """Bounded outside-aperture search, independent of scene coordinates.

    Three halving levels of standoff and three samples in each aperture axis
    yield 27 proposals. Lateral samples span the opening width; vertical samples
    span its central half. When ``include_inverted_roll`` is true (LiDAR-enabled
    sessions), 18 additional mid/upper-elevation proposals roll the wrist 180 deg
    (up=-vertical) so the Mid-360S -7..+52 deg cone points upward and covers the
    doorway ceiling region without lowering the wrist toward the pedestal.
    These are search resolution choices, not clearances or motion permission.
    Entry's separate scheduler still allows four attempts. Native IK and the
    full-arm guard decide whether a proposed endpoint and route are legal.
    """
    from luggage_planning.geometry.container_aim_utils import look_at_quaternion

    center = corners.mean(axis=0)
    normal, lateral, up = axes
    point = baseline.pose.position
    distance = float((np.array([point.x, point.y, point.z])-center)@normal)
    if not np.isfinite(distance) or distance <= 0:
        raise ValueError('STARTUP_VIEW_BASELINE_NOT_OUTSIDE_APERTURE')
    width = float(np.ptp((corners-center)@lateral))
    height = float(np.ptp((corners-center)@up))
    lateral_samples = np.linspace(-width/2, width/2, 3)
    vertical_samples = np.linspace(-height/4, height/4, 3)
    proposals = []
    for depth_level in range(3):
        for lateral_index, lateral_offset in enumerate(lateral_samples):
            for vertical_index, vertical_offset in enumerate(vertical_samples):
                name = f'entry_d{depth_level}_u{lateral_index}_v{vertical_index}'
                if (depth_level, lateral_index, vertical_index) == (0, 1, 1):
                    proposals.append(('baseline', copy.deepcopy(baseline)))
                    continue
                eye = (center+normal*distance/(2**depth_level)
                       +lateral*lateral_offset+up*vertical_offset)
                pose = copy.deepcopy(baseline)
                pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float, eye)
                quaternion = look_at_quaternion(eye, center, up=up.tolist())
                (pose.pose.orientation.x, pose.pose.orientation.y,
                 pose.pose.orientation.z, pose.pose.orientation.w) = map(float, quaternion)
                proposals.append((name, pose))
    if include_inverted_roll:
        inverted_up = (-up).tolist()
        for depth_level in range(3):
            for lateral_index, lateral_offset in enumerate(lateral_samples):
                for vertical_index in (1, 2):
                    vertical_offset = vertical_samples[vertical_index]
                    name = f'entry_flip_d{depth_level}_u{lateral_index}_v{vertical_index}'
                    eye = (center+normal*distance/(2**depth_level)
                           +lateral*lateral_offset+up*vertical_offset)
                    pose = copy.deepcopy(baseline)
                    pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float, eye)
                    quaternion = look_at_quaternion(eye, center, up=inverted_up)
                    (pose.pose.orientation.x, pose.pose.orientation.y,
                     pose.pose.orientation.z, pose.pose.orientation.w) = map(float, quaternion)
                    proposals.append((name, pose))
    return proposals
