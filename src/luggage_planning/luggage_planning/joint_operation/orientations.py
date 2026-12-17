"""Stable cuboid dimension permutations; physical rotation remains separate.

The horizontal operation supports WDH and DWH only. The remaining IDs are
representable, but configuration cannot silently grant a qualified flip motion.
Dimensions are sizes, never container-frame coordinates.
"""
from enum import Enum

from luggage_planning.placement_prior.contracts import finite_tuple


class OrientationId(str, Enum):
    WDH = 'wdh'
    DWH = 'dwh'
    WHD = 'whd'
    HWD = 'hwd'
    DHW = 'dhw'
    HDW = 'hdw'


AXES = {
    OrientationId.WDH: (0, 1, 2), OrientationId.DWH: (1, 0, 2),
    OrientationId.WHD: (0, 2, 1), OrientationId.HWD: (2, 0, 1),
    OrientationId.DHW: (1, 2, 0), OrientationId.HDW: (2, 1, 0),
}
HORIZONTAL_ORIENTATIONS = (OrientationId.WDH, OrientationId.DWH)


def allowed_orientations(values, *, supported=HORIZONTAL_ORIENTATIONS):
    try:
        result = tuple(OrientationId(value) for value in values)
    except (TypeError, ValueError) as error:
        raise ValueError('UNKNOWN_ORIENTATION_ID') from error
    if not result or len(set(result)) != len(result):
        raise ValueError('NONEMPTY_DISTINCT_ORIENTATION_SUBSET_REQUIRED')
    unsupported = set(result) - set(supported)
    if unsupported:
        raise ValueError('UNSUPPORTED_OPERATION_ORIENTATION:'+','.join(sorted(unsupported)))
    return result


def oriented_dimensions(dimensions_wdh, orientation_id):
    dimensions = finite_tuple(dimensions_wdh, 3, 'dimensions_wdh')
    if min(dimensions) <= 0:
        raise ValueError('POSITIVE_BOX_DIMENSIONS_REQUIRED')
    return tuple(dimensions[index] for index in AXES[OrientationId(orientation_id)])


def horizontal_orientation(pose):
    """Current upright box operations; directed yaw remains in the full pose."""
    from luggage_description.frame_transforms import rotate_vector
    up = rotate_vector(pose.quaternion_xyzw, (0., 0., 1.))
    if any(abs(a-b) > 1e-6 for a, b in zip(up, (0., 0., 1.))):
        raise ValueError('UNSUPPORTED_OPERATION_ORIENTATION:non-horizontal')
    axis = rotate_vector(pose.quaternion_xyzw, (1., 0., 0.))
    return OrientationId.WDH if abs(axis[0]) >= abs(axis[1]) else OrientationId.DWH


def search_orientation(pose, manual_side_pose=None):
    """Only a directed read-only study may pin one exact depth-up transform."""
    if manual_side_pose is None:
        return horizontal_orientation(pose)
    from luggage_description.placement_rotation import placement_rotation
    from .contracts import _same_pose
    rotation = placement_rotation(pose.quaternion_xyzw)
    if not rotation.depth_up or not _same_pose(manual_side_pose, pose):
        raise ValueError('STUDY_TARGET_MISMATCH')
    return OrientationId.HWD if rotation.swapped else OrientationId.WHD
