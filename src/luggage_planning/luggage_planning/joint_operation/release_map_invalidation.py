"""Withdraw empty-region authority from a released payload's uncertain volume.

The planned settled target is an invalidation bound, never observed occupancy.
Only the existing owner may remove prior authority; measured hits are retained.
"""
from itertools import product

from luggage_description.payload_geometry.transforms import rotate_vector
from .settlement import DEFAULT_SETTLEMENT_LIMIT_M, checked_interval


def released_envelope_bounds(geometry, container_from_settled_box):
    center, quaternion = geometry.conservative_pose_at_box(
        container_from_settled_box.translation, container_from_settled_box.quaternion_xyzw)
    half = tuple(v/2 for v in geometry.conservative.dimensions_wdh)
    corners = []
    for signs in product((-1., 1.), repeat=3):
        offset = rotate_vector(quaternion, tuple(a*b for a, b in zip(half, signs)))
        corners.append(tuple(a+b for a, b in zip(center, offset)))
    return tuple(min(p[i] for p in corners) for i in range(3)), tuple(max(p[i] for p in corners) for i in range(3))


def invalidate_released_region(port, source, geometry, container_from_settled_box, *, deadline,
                               predicted_settlement_interval_m=None,
                               max_predicted_settlement_m=DEFAULT_SETTLEMENT_LIMIT_M):
    begin, end = released_envelope_bounds(geometry, container_from_settled_box)
    if predicted_settlement_interval_m is not None and source.verified_empty_sha256:
        _, hi = checked_interval(predicted_settlement_interval_m, max_predicted_settlement_m)
        begin = (*begin[:2], begin[2] - hi)
    return port.invalidate_verified_empty(source, begin_container=begin, end_container=end,
                                          reason='physical_payload_released', deadline=deadline)
