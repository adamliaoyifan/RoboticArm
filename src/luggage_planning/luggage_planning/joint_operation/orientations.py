"""Dimension permutations and the placement faces available to joint search."""
from enum import Enum
import math

from luggage_description.placement_rotation import placement_rotation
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
DEPTH_UP_ORIENTATIONS = (OrientationId.WHD, OrientationId.HWD)
SUPPORTED_ORIENTATIONS = HORIZONTAL_ORIENTATIONS + DEPTH_UP_ORIENTATIONS


def allowed_orientations(values, *, supported=SUPPORTED_ORIENTATIONS):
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


def check_orientation_backend(allowed, *, native_ranker=True, cpp_decision=False):
    if cpp_decision and set(allowed) != set(HORIZONTAL_ORIENTATIONS):
        raise ValueError('CPP_DECISION_REQUIRES_WDH_DWH')
    if not native_ranker and any(o in DEPTH_UP_ORIENTATIONS for o in allowed):
        raise ValueError('DEPTH_UP_REQUIRES_NATIVE_POSITION_RANKER')


def placement_grids(allowed):
    """Query one base face per height, preserving both directed headings."""
    grids = []
    for depth_up, pair in ((False, HORIZONTAL_ORIENTATIONS), (True, DEPTH_UP_ORIENTATIONS)):
        headings = tuple(i*math.pi/2 for i in range(4) if pair[i % 2] in allowed)
        if headings:
            grids.append((depth_up, headings))
    return tuple(grids)


def placement_orientation(pose):
    """Classify a settled pose without changing its directed quaternion."""
    try:
        rotation = placement_rotation(pose.quaternion_xyzw)
    except ValueError as error:
        raise ValueError('UNSUPPORTED_OPERATION_ORIENTATION:invalid-pose') from error
    pair = DEPTH_UP_ORIENTATIONS if rotation.depth_up else HORIZONTAL_ORIENTATIONS
    return pair[int(rotation.swapped)]
