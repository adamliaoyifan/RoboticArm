"""Continuous suction-pivot yaw envelope; no sensor, ROS or truth inputs.

For a corner (x,y,z), rotating about tool Z gives
x'=x*cos(a)-y*sin(a), y'=x*sin(a)+y*cos(a). Each component's
extrema occur at interval endpoints or derivative zeros. A linear functional
of a cuboid attains its extrema at a corner, so enumerating these critical
angles for every expanded corner encloses the entire continuous family.
Translation uncertainty is added afterwards in tool axes (Minkowski sum).
For nonparallel box/contact axes, height and away-position allowances extend
both ways: a fitted normal alone does not identify a one-sided contact plane.
This enclosure does not certify contact quality or suction support.
"""
from dataclasses import dataclass, asdict
from itertools import product
import math

from ._base import ContractViolation, digest_of, finite_tuple, positive_dimensions, unit_quaternion
from .transforms import rotate_vector, transform_point


@dataclass(frozen=True)
class EnvelopeLimits:
    yaw_half_range_deg: float
    size_growth_fraction_wdh: tuple
    position_half_range_tool_xy_m: tuple
    away_from_contact_position_error_m: float

    def __post_init__(self):
        yaw = self.yaw_half_range_deg
        if isinstance(yaw, bool) or not isinstance(yaw, (int, float)) or not math.isfinite(yaw) or not 0 <= yaw <= 180:
            raise ContractViolation('PAYLOAD_ENVELOPE_CONFIG_INVALID: yaw must be in [0,180] degrees')
        object.__setattr__(self, 'yaw_half_range_deg', float(yaw))
        for name, length in (('size_growth_fraction_wdh', 3),
                             ('position_half_range_tool_xy_m', 2)):
            raw = getattr(self, name)
            if not isinstance(raw, (list, tuple)) or len(raw) != length or any(
                    isinstance(v, bool) or not isinstance(v, (int, float)) for v in raw):
                raise ContractViolation('PAYLOAD_ENVELOPE_CONFIG_INVALID: %d numeric values required for %s' % (length, name))
            values = finite_tuple(raw, length, name)
            if any(v < 0 for v in values):
                raise ContractViolation('PAYLOAD_ENVELOPE_CONFIG_INVALID: negative margin')
            if name == 'size_growth_fraction_wdh' and any(v > 1 for v in values):
                raise ContractViolation('PAYLOAD_ENVELOPE_CONFIG_INVALID: size growth fraction exceeds 1')
            object.__setattr__(self, name, values)
        error = self.away_from_contact_position_error_m
        if isinstance(error, bool) or not isinstance(error, (int, float)) or not math.isfinite(error) or error < 0:
            raise ContractViolation('PAYLOAD_ENVELOPE_CONFIG_INVALID: invalid away-from-contact position error')
        object.__setattr__(self, 'away_from_contact_position_error_m', float(error))


@dataclass(frozen=True)
class PlanarPaddingPolicy:
    """Per-face padding in measured box X/Y; resolve once before transport.

    The existing wire carries equivalent dimension growth fractions bound to
    the measured dimensions. It never asks a downstream consumer to add padding.
    """
    planar_padding_m: float

    def __post_init__(self):
        value = self.planar_padding_m
        if (isinstance(value, bool) or not isinstance(value, (int, float))
                or not math.isfinite(value) or value < 0):
            raise ContractViolation('PAYLOAD_ENVELOPE_CONFIG_INVALID: invalid planar padding')
        object.__setattr__(self, 'planar_padding_m', float(value))

    def resolve(self, dimensions):
        return EnvelopeLimits(0., (2*self.planar_padding_m/dimensions[0],
                                  2*self.planar_padding_m/dimensions[1], 0.),
                              (0., 0.), 0.)


@dataclass(frozen=True)
class LocalAxisMarginPolicy:
    """Absolute per-face padding on the measured box axes, resolved once.

    Longitudinal/lateral pad both faces of box axes 0/1. Vertical padding is
    one-sided per face: the actual suction contact face is the physically
    upper face and grows by ``upper_margin_m``; the face away from suction is
    physically lower and grows by ``lower_margin_m``. A tilted contact cannot
    identify the suction face, so the larger vertical margin encloses both
    possibilities. The envelope keeps the measured orientation and centre
    axes; consumers transform the frozen result and never pad again.
    """
    longitudinal_margin_m: float
    lateral_margin_m: float
    upper_margin_m: float
    lower_margin_m: float

    _FIELDS = ('longitudinal_margin_m', 'lateral_margin_m',
               'upper_margin_m', 'lower_margin_m')

    def __post_init__(self):
        for name in self._FIELDS:
            value = getattr(self, name)
            if (isinstance(value, bool) or not isinstance(value, (int, float))
                    or not math.isfinite(value) or value < 0):
                raise ContractViolation(
                    'PAYLOAD_ENVELOPE_CONFIG_INVALID: invalid %s' % name)
            object.__setattr__(self, name, float(value))

    def resolve(self, dimensions, translation, quaternion):
        """Freeze one measured pose into its padded envelope and applied margins."""
        dimensions = positive_dimensions(dimensions, 'dimensions_wdh')
        translation = finite_tuple(translation, 3, 't_tool_box.translation')
        quaternion = unit_quaternion(quaternion, 't_tool_box.quaternion')
        away_local_sign, _ = _contact_face_signs(dimensions, translation, quaternion)
        if away_local_sign is None:
            applied_upper = applied_lower = max(self.upper_margin_m, self.lower_margin_m)
        else:
            applied_upper, applied_lower = self.upper_margin_m, self.lower_margin_m
        limits = LocalAxisLimits((2*self.longitudinal_margin_m/dimensions[0],
                                  2*self.lateral_margin_m/dimensions[1],
                                  applied_upper/dimensions[2]), applied_lower)
        return LocalAxisMargins(limits.build(dimensions, translation, quaternion),
                                applied_upper, applied_lower)


@dataclass(frozen=True)
class LocalAxisLimits:
    """V2 provenance. Local size growth covers XY and the suction side.
    The separate away-from-contact distance covers the opposite face.
    """
    size_growth_fraction_wdh: tuple
    lower_margin_m: float

    def __post_init__(self):
        checked = EnvelopeLimits(0., self.size_growth_fraction_wdh, (0., 0.), self.lower_margin_m)
        object.__setattr__(self, 'size_growth_fraction_wdh', checked.size_growth_fraction_wdh)
        object.__setattr__(self, 'lower_margin_m', checked.away_from_contact_position_error_m)

    def build(self, dimensions, translation, quaternion):
        gx, gy, gz = self.size_growth_fraction_wdh
        upper = gz * dimensions[2]
        lower = self.lower_margin_m
        sign, _ = _contact_face_signs(dimensions, translation, quaternion)
        if sign is None and not math.isclose(lower, upper, abs_tol=1e-12, rel_tol=0.):
            raise ContractViolation('PAYLOAD_TILTED_MARGIN_ASYMMETRY')
        shift = 0. if sign is None else sign * (lower-upper) / 2
        offset = rotate_vector(quaternion, (0., 0., shift))
        centre = tuple(a+b for a,b in zip(translation, offset))
        padded = (dimensions[0]*(1+gx), dimensions[1]*(1+gy), dimensions[2]+upper+lower)
        return PayloadEnvelope(padded, centre, quaternion, self,
                               digest_of(dimensions, translation, quaternion))


def frozen_limits(record):
    return LocalAxisLimits(**record) if 'lower_margin_m' in record else EnvelopeLimits(**record)


def departure_fields(envelope):
    limits = envelope.limits
    return dict(lower_margin_m=limits.lower_margin_m) if isinstance(limits, LocalAxisLimits) else {}


@dataclass(frozen=True)
class PayloadEnvelope:
    dimensions_wdh: tuple
    t_tcp_box_translation: tuple
    t_tcp_box_quaternion_xyzw: tuple
    limits: EnvelopeLimits | LocalAxisLimits
    nominal_digest: str

    def to_dict(self):
        return asdict(self)

    def digest(self):
        family = 'local-axis-envelope-v1' if isinstance(self.limits, LocalAxisLimits) else 'tool-pivot-yaw-envelope-v1'
        return digest_of(family, self.to_dict())


def sinusoid_bounds(a, b, lower, upper):
    """Exact candidate extrema of a*cos(theta)+b*sin(theta)."""
    angles = [lower, upper]
    phase = math.atan2(b, a)
    first = math.ceil((lower - phase) / math.pi)
    last = math.floor((upper - phase) / math.pi)
    angles.extend(phase + k * math.pi for k in range(first, last + 1))
    values = [a * math.cos(t) + b * math.sin(t) for t in angles]
    return min(values), max(values)


def _contact_face_signs(dimensions, translation, quaternion):
    """(away_local_sign, away_tool_sign) for a parallel contact, else (None, None).

    Returns the box-local and tool-Z direction of the face away from suction.
    """
    axis = rotate_vector(quaternion, (0., 0., 1.))
    # Retain the existing numerical parallelism tolerance, not a physical
    # acceptance angle. Surface-quality gates own admissible contact normals.
    if math.hypot(axis[0], axis[1]) > 1e-9:
        # A tilted top may cross tool Z=0. Face-centre distances in tool Z
        # cannot identify the contact side for an eccentric grasp. Enclose
        # either one-sided growth without inventing a face/angle prior.
        return None, None
    z_faces = [transform_point(translation, quaternion,
               (0., 0., sign * dimensions[2] / 2))[2] for sign in (-1, 1)]
    # Existing parallel contact construction and archive identity remain
    # unchanged, including its measured face-plane arithmetic tolerance.
    z_faces = [0. if abs(value) <= 1e-6 else value for value in z_faces]
    if (z_faces[0] * z_faces[1] < 0 or
            abs(abs(z_faces[0]) - abs(z_faces[1])) <= 1e-9):
        raise ContractViolation('PAYLOAD_ENVELOPE_CONTACT_FACE_AMBIGUOUS: cannot identify face away from suction origin')
    away_face_index = 0 if abs(z_faces[0]) > abs(z_faces[1]) else 1
    near_face_index = 1 - away_face_index
    away_local_sign = -1 if away_face_index == 0 else 1
    away_tool_sign = (-1 if z_faces[away_face_index] < z_faces[near_face_index] else 1)
    return away_local_sign, away_tool_sign


def _expanded_tool_corners(dimensions, translation, quaternion, limits):
    dimensions = positive_dimensions(dimensions, 'dimensions_wdh')
    translation = finite_tuple(translation, 3, 't_tool_box.translation')
    quaternion = unit_quaternion(quaternion, 't_tool_box.quaternion')
    away_local_sign, away_tool_sign = _contact_face_signs(dimensions, translation, quaternion)
    growth = limits.size_growth_fraction_wdh
    half_xy = [dimensions[i] * (1 + growth[i]) / 2 for i in range(2)]
    z_low, z_high = -dimensions[2] / 2, dimensions[2] / 2
    if away_local_sign is None or away_local_sign < 0:
        z_low -= dimensions[2] * growth[2]
    if away_local_sign is None or away_local_sign > 0:
        z_high += dimensions[2] * growth[2]
    corners = tuple(transform_point(translation, quaternion, (sx * half_xy[0], sy * half_xy[1], z))
                    for sx, sy, z in product((-1, 1), (-1, 1), (z_low, z_high)))
    return corners, away_tool_sign, rotate_vector(quaternion, (0., 0., 1.))


def build_envelope(dimensions, translation, quaternion, limits):
    dimensions = positive_dimensions(dimensions, 'dimensions_wdh')
    translation = finite_tuple(translation, 3, 't_tool_box.translation')
    quaternion = unit_quaternion(quaternion, 't_tool_box.quaternion')
    if isinstance(limits, LocalAxisLimits):
        return limits.build(dimensions, translation, quaternion)
    if isinstance(limits, LocalAxisMarginPolicy):
        return limits.resolve(dimensions, translation, quaternion).envelope
    if isinstance(limits, PlanarPaddingPolicy):
        limits = limits.resolve(dimensions)
    # Planar-only growth preserves the measured axes, centre and height.
    # Tool-axis reboxing would reintroduce yaw growth and height inflation.
    if (limits.yaw_half_range_deg == 0.
            and limits.size_growth_fraction_wdh[2] == 0.
            and not any(limits.position_half_range_tool_xy_m)
            and limits.away_from_contact_position_error_m == 0.):
        padded = (dimensions[0]*(1+limits.size_growth_fraction_wdh[0]),
                  dimensions[1]*(1+limits.size_growth_fraction_wdh[1]), dimensions[2])
        return PayloadEnvelope(padded, translation, quaternion, limits,
                               digest_of(dimensions, translation, quaternion))
    corners, away_tool_sign, axis = _expanded_tool_corners(dimensions, translation, quaternion, limits)
    radius = math.radians(limits.yaw_half_range_deg)
    low, high = [math.inf] * 3, [-math.inf] * 3
    for x, y, z in corners:
        bounds = (sinusoid_bounds(x, -y, -radius, radius),
                  sinusoid_bounds(y, x, -radius, radius), (z, z))
        for i, (lo, hi) in enumerate(bounds):
            low[i] = min(low[i], lo)
            high[i] = max(high[i], hi)
    # Outward arithmetic allowance, not a physical uncertainty margin.
    for i, margin in enumerate(limits.position_half_range_tool_xy_m):
        low[i] -= margin + 1e-12
        high[i] += margin + 1e-12
    if away_tool_sign is None or away_tool_sign < 0:
        low[2] -= limits.away_from_contact_position_error_m + 1e-12
    if away_tool_sign is None or away_tool_sign > 0:
        high[2] += limits.away_from_contact_position_error_m + 1e-12
    return PayloadEnvelope(
        tuple(hi - lo for lo, hi in zip(low, high)),
        tuple((hi + lo) / 2 for lo, hi in zip(low, high)),
        # Tool-aligned cuboid; +Z stays in the nominal box-Z hemisphere.
        # With tilt this is not the nominal box orientation. Consumers must
        # transform its full pose, including when converting solver targets.
        ((0., 0., 0., 1.) if axis[2] > 0 else (1., 0., 0., 0.)), limits,
        digest_of(dimensions, translation, quaternion))


@dataclass(frozen=True)
class LocalAxisMargins:
    envelope: PayloadEnvelope
    upper_margin_m: float
    lower_margin_m: float


def collision_payload(attachment):
    """Geometry view only. Never substitute this for nominal target synthesis."""
    return getattr(attachment, 'collision_envelope', None) or attachment
