"""Read-only envelope accounting from the same continuous uncertainty family.

Bounds are exact directional extrema, not sampled yaw angles. The physical
family excludes the builder's 1e-12 outward arithmetic allowance. This module
does not produce collision geometry or qualify a smaller execution envelope.
"""
from dataclasses import replace
from itertools import product
import math

from ._base import ContractViolation, finite_tuple, unit_quaternion
from .payload_envelope import LocalAxisLimits, _expanded_tool_corners, sinusoid_bounds
from .transforms import compose_transform, invert_transform, rotate_vector, transform_point


def family_bounds(attachment, limits, *, frame_from_tool_translation, frame_from_tool_quaternion):
    """Continuous family AABB in an explicitly supplied target frame (metres)."""
    translation = finite_tuple(frame_from_tool_translation, 3, 'frame_from_tool_translation')
    quaternion = unit_quaternion(frame_from_tool_quaternion, 'frame_from_tool_quaternion')
    corners, away_sign, _ = _expanded_tool_corners(attachment.measured_dimensions_wdh,
        attachment.t_tool_box_translation, attachment.t_tool_box_quaternion_xyzw, limits)
    radius = math.radians(limits.yaw_half_range_deg)
    inverse_q = (-quaternion[0], -quaternion[1], -quaternion[2], quaternion[3])
    position = limits.position_half_range_tool_xy_m
    away = limits.away_from_contact_position_error_m
    z_errors = (-away if away_sign is None or away_sign < 0 else 0.,
                away if away_sign is None or away_sign > 0 else 0.)
    low, high = [], []
    for axis in range(3):
        direction = tuple(float(i == axis) for i in range(3))
        nx, ny, nz = rotate_vector(inverse_q, direction)
        extents = [sinusoid_bounds(nx*x+ny*y, -nx*y+ny*x, -radius, radius)
                   for x,y,z in corners]
        lo = min(bounds[0]+nz*point[2] for bounds,point in zip(extents,corners))
        hi = max(bounds[1]+nz*point[2] for bounds,point in zip(extents,corners))
        xy_error = abs(nx)*position[0]+abs(ny)*position[1]
        low.append(translation[axis]+lo-xy_error+min(nz*z for z in z_errors))
        high.append(translation[axis]+hi+xy_error+max(nz*z for z in z_errors))
    return dict(low=tuple(low), high=tuple(high))


def _box_bounds(dimensions, translation, quaternion):
    corners = [transform_point(translation, quaternion, point)
               for point in product(*[(-d/2,d/2) for d in dimensions])]
    return dict(low=tuple(min(p[i] for p in corners) for i in range(3)),
                high=tuple(max(p[i] for p in corners) for i in range(3)))


def envelope_accounting(attachment, authority):
    """Audit a carried or retained authority; refuse mismatched/settled inputs.

    Ordered increments telescope exactly. They are not independent uncertainty
    estimates: width/height/yaw interact, and changing order changes attribution.
    """
    from .phase_geometry import carried_geometry
    source = carried_geometry(attachment, object_id=authority.geometry.object_id,
                              measurement_id=authority.geometry.measurement_id)
    if authority.geometry.phase not in ('carried', 'release_pending', 'placed_retained'):
        raise ContractViolation('RETAINED_ENVELOPE_ACCOUNTING_PHASE_REQUIRED')
    if authority.geometry.phase != 'carried':
        source = source.retain_after_release('release_pending')
    if authority.geometry.phase == 'placed_retained':
        source = source.retain_after_release('placed_retained')
    if source != authority.geometry:
        raise ContractViolation('ENVELOPE_ACCOUNTING_AUTHORITY_MISMATCH')
    limits = attachment.conservative.limits
    frame_tool = compose_transform(authority.nominal_translation, authority.nominal_quaternion_xyzw,
        *invert_transform(attachment.t_tool_box_translation, attachment.t_tool_box_quaternion_xyzw))
    nominal = _box_bounds(attachment.measured_dimensions_wdh,
                          authority.nominal_translation, authority.nominal_quaternion_xyzw)
    stages = [dict(name='nominal', bounds=nominal)]
    if isinstance(limits, LocalAxisLimits):
        expanded = source.collision_dimensions_wdh
        xy = (*expanded[:2], attachment.measured_dimensions_wdh[2])
        stages.append(dict(name='width_depth_growth', bounds=_box_bounds(
            xy, authority.nominal_translation, authority.nominal_quaternion_xyzw)))
        stages.append(dict(name='height_growth', bounds=_box_bounds(expanded, *authority.collision_pose)))
        mode = 'local_axis_faces'
    else:
        zero = replace(limits, yaw_half_range_deg=0., size_growth_fraction_wdh=(0.,0.,0.),
                       position_half_range_tool_xy_m=(0.,0.), away_from_contact_position_error_m=0.)
        xy = replace(zero, size_growth_fraction_wdh=(*limits.size_growth_fraction_wdh[:2],0.))
        size = replace(xy, size_growth_fraction_wdh=limits.size_growth_fraction_wdh)
        yaw = replace(size, yaw_half_range_deg=limits.yaw_half_range_deg)
        for name, model in (('width_depth_growth',xy), ('height_growth',size),
                            ('tool_pivot_yaw',yaw), ('position_error',limits)):
            bounds = family_bounds(attachment, model, frame_from_tool_translation=frame_tool[0],
                                   frame_from_tool_quaternion=frame_tool[1])
            stages.append(dict(name=name, bounds=bounds))
        _, away_sign, _ = _expanded_tool_corners(attachment.measured_dimensions_wdh,
            attachment.t_tool_box_translation, attachment.t_tool_box_quaternion_xyzw, limits)
        mode = 'both_sides_unqualified_contact' if away_sign is None else 'one_sided_parallel_contact'
    stages.append(dict(name='box_representation_and_roundoff', bounds=_box_bounds(
        source.collision_dimensions_wdh, *authority.collision_pose)))
    for previous, current in zip(stages, stages[1:]):
        current['outward_low_m'] = tuple(a-b for a,b in zip(previous['bounds']['low'],current['bounds']['low']))
        current['outward_high_m'] = tuple(b-a for a,b in zip(previous['bounds']['high'],current['bounds']['high']))
    return dict(schema='envelope-accounting-v1', frame_id=authority.frame_id,
        attachment_digest=attachment.digest(), authority_digest=source.digest(),
        phase=source.phase, authority=authority.record(),
        height_growth_mode=mode,
        attribution='ordered_increments_not_independent_errors',
        execution_authorized=False, stages=stages)
