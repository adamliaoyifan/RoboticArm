"""Observed crossings of the checked raw-joint polyline, in either direction.

This is an independent FK/physical-opening witness at the existing .01rad
discipline, not a replacement for full-arm/payload native collision checking.
Rest-to-rest carry timing follows each straight joint segment monotonically.
"""
import math
import numpy as np

from luggage_planning.joint_operation.aperture_geometry import box_vertices, transform_vertices
from luggage_planning.placement_prior.contracts import Transform, finite_tuple


def _payload_plane_fits(aperture, geometry, tool):
    envelope = geometry.conservative
    tool_from_box = Transform(envelope.t_tcp_box_translation, envelope.t_tcp_box_quaternion_xyzw)
    vertices = transform_vertices(tool.compose(tool_from_box), box_vertices(envelope.dimensions_wdh))
    coordinates = (vertices-aperture.origin) @ aperture.axes
    if coordinates[:, 0].min() > 0 or coordinates[:, 0].max() < 0:
        return True
    cross_section = [row[1:] for row in coordinates if abs(row[0]) <= 1e-9]
    # box_vertices uses binary corner order; XOR one bit enumerates box edges.
    for index, left in enumerate(coordinates):
        for bit in (1, 2, 4):
            other = index ^ bit
            if other <= index:
                continue
            right = coordinates[other]
            if left[0]*right[0] < 0:
                fraction = left[0]/(left[0]-right[0])
                cross_section.append(left[1:]+fraction*(right[1:]-left[1:]))
    # Exact plane section, rather than requiring parts remaining outside the
    # opening to fit its entire projected rectangle. Numerical slack only.
    return all(np.all(point >= aperture.lower-1e-9) and np.all(point <= aperture.upper+1e-9)
               for point in cross_section)


def crossing_witnesses(rows, aperture, geometry, forward, *, stopped=lambda: False, maximum_rows=50000):
    """Return (complete, reason, witnesses); preserve raw winding and direction."""
    rows = tuple(finite_tuple(row, 6, 'opening path row') for row in rows)
    if not 2 <= len(rows) <= maximum_rows:
        return False, 'APERTURE_PATH_CARDINALITY', ()
    witnesses, previous, zero = [], None, None
    visited = 0
    for start, end in zip(rows, rows[1:]):
        count = max(1, math.ceil(max(abs(a-b) for a,b in zip(start,end))/.01))
        if visited+count+(0 if visited else 1) > maximum_rows:
            return False, 'APERTURE_WITNESS_RESOURCE_LIMIT', tuple(witnesses)
        for index in range(count+1):
            if index == 0 and visited:
                continue
            if stopped():
                return False, 'CANCELLED_OR_DEADLINE', tuple(witnesses)
            visited += 1
            q = tuple(a+(b-a)*index/count for a,b in zip(start,end))
            tool = forward(q)
            if not _payload_plane_fits(aperture, geometry, tool):
                return False, 'PAYLOAD_CROSSING_OUTSIDE_APERTURE', tuple(witnesses)
            normal = float(aperture.coordinates(tool.translation)[0])
            if abs(normal) <= 1e-9:
                if zero is None:
                    zero = q
                continue
            if previous is not None and (normal > 0) != (previous[1] > 0):
                root = zero
                if root is None:
                    left, right, left_n = previous[0], q, previous[1]
                    for _ in range(48):
                        if stopped():
                            return False, 'CANCELLED_OR_DEADLINE', tuple(witnesses)
                        root = tuple((a+b)/2 for a,b in zip(left,right))
                        middle_n = float(aperture.coordinates(forward(root).translation)[0])
                        if abs(middle_n) <= 1e-9:
                            break
                        if (middle_n > 0) == (left_n > 0):
                            left, left_n = root, middle_n
                        else:
                            right = root
                if not _payload_plane_fits(aperture, geometry, forward(root)):
                    return False, 'PAYLOAD_CROSSING_OUTSIDE_APERTURE', tuple(witnesses)
                witnesses.append(dict(joints=root, direction='in' if normal > 0 else 'out'))
            previous, zero = (q, normal), None
    return True, 'CHECKED_POLYLINE_APERTURE_WITNESSES', tuple(witnesses)
