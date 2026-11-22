"""Withdraw empty-region authority from a released payload's uncertain volume.

The planned settled target is an invalidation bound, never observed occupancy.
Only the existing owner may remove prior authority; measured hits are retained.
"""
from itertools import product

from luggage_description.payload_geometry.transforms import rotate_vector


def released_envelope_bounds(geometry, container_from_settled_box):
    center, quaternion = geometry.conservative_pose_at_box(
        container_from_settled_box.translation, container_from_settled_box.quaternion_xyzw)
    half = tuple(v/2 for v in geometry.conservative.dimensions_wdh)
    corners = []
    for signs in product((-1., 1.), repeat=3):
        offset = rotate_vector(quaternion, tuple(a*b for a, b in zip(half, signs)))
        corners.append(tuple(a+b for a, b in zip(center, offset)))
    return tuple(min(p[i] for p in corners) for i in range(3)), tuple(max(p[i] for p in corners) for i in range(3))


def invalidate_released_region(port, source, geometry, container_from_settled_box, *, deadline):
    begin, end = released_envelope_bounds(geometry, container_from_settled_box)
    return port.invalidate_verified_empty(source, begin_container=begin, end_container=end,
                                          reason='physical_payload_released', deadline=deadline)
