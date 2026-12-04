"""Canonical phase geometry, independent of ROS and of any map writer.

Nominal geometry and the collision envelope are different named views of one
measurement. A consumer transforms this record; it must not inflate it again.
A phase replacement is a new immutable version, never a mutation of a shape.
"""
from dataclasses import dataclass, asdict, replace
import hashlib
import json

from ._base import ContractViolation, finite_tuple, positive_dimensions, unit_quaternion
from .transforms import compose_transform

SCHEMA = 'canonical-cargo-geometry-v1'
PHASES = ('carried', 'release_pending', 'placed_retained', 'settled')


def _json(value):
    return json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False)


def _text(value, field):
    if not isinstance(value, str) or not value.strip():
        raise ContractViolation('GEOMETRY_IDENTITY_REQUIRED:'+field)
    return value


@dataclass(frozen=True)
class PhaseGeometry:
    object_id: str
    measurement_id: str
    phase: str
    version: int
    nominal_dimensions_wdh: tuple
    collision_dimensions_wdh: tuple
    box_from_collision_translation: tuple
    box_from_collision_quaternion_xyzw: tuple
    measurement_geometry_digest: str
    # Each uncertainty is a unique named source and its exact serialized model.
    uncertainty_sources: tuple
    qualification_id: str = ''
    previous_digest: str = ''

    def __post_init__(self):
        for name in ('object_id', 'measurement_id', 'measurement_geometry_digest'):
            _text(getattr(self, name), name)
        if self.phase not in PHASES or type(self.version) is not int or not 1 <= self.version < 2**64:
            raise ContractViolation('INVALID_PHASE_GEOMETRY_VERSION')
        for name in ('nominal_dimensions_wdh', 'collision_dimensions_wdh'):
            object.__setattr__(self, name, positive_dimensions(getattr(self, name), name))
        object.__setattr__(self, 'box_from_collision_translation', finite_tuple(
            self.box_from_collision_translation, 3, 'box_from_collision_translation'))
        object.__setattr__(self, 'box_from_collision_quaternion_xyzw', unit_quaternion(
            self.box_from_collision_quaternion_xyzw, 'box_from_collision_quaternion_xyzw'))
        sources = tuple(tuple(row) for row in self.uncertainty_sources)
        if any(len(row) != 2 for row in sources) or len({row[0] for row in sources}) != len(sources):
            raise ContractViolation('DUPLICATE_GEOMETRY_UNCERTAINTY')
        for name, evidence in sources:
            _text(name, 'uncertainty_name'); _text(evidence, 'uncertainty_evidence')
        object.__setattr__(self, 'uncertainty_sources', sources)
        if self.phase == 'settled' and not self.qualification_id:
            raise ContractViolation('SETTLED_SPATIAL_QUALIFICATION_REQUIRED')
        if len(self.measurement_geometry_digest) != 64:
            raise ContractViolation('MEASUREMENT_GEOMETRY_DIGEST_REQUIRED')
        if self.version > 1 and len(self.previous_digest) != 64:
            raise ContractViolation('PREVIOUS_GEOMETRY_VERSION_REQUIRED')

    def digest(self):
        return hashlib.sha256(_json(dict(schema=SCHEMA, **asdict(self))).encode()).hexdigest()

    def record(self):
        return dict(schema=SCHEMA, **asdict(self), digest=self.digest())

    @classmethod
    def from_record(cls, value):
        data = dict(value)
        if data.pop('schema', None) != SCHEMA:
            raise ContractViolation('PHASE_GEOMETRY_SCHEMA_MISMATCH')
        expected = data.pop('digest', None)
        result = cls(**data)
        if result.digest() != expected:
            raise ContractViolation('PHASE_GEOMETRY_DIGEST_MISMATCH')
        return result

    def at_box(self, translation, quaternion):
        return compose_transform(translation, quaternion,
            self.box_from_collision_translation, self.box_from_collision_quaternion_xyzw)

    def retain_after_release(self, phase):
        if phase not in ('release_pending', 'placed_retained'):
            raise ContractViolation('CONSERVATIVE_RELEASE_PHASE_REQUIRED')
        if self.phase == phase:
            return self
        allowed = {'carried': 'release_pending', 'release_pending': 'placed_retained'}
        if allowed.get(self.phase) != phase:
            raise ContractViolation('GEOMETRY_PHASE_TRANSITION_REFUSED')
        return replace(self, phase=phase, version=self.version+1, previous_digest=self.digest())


def carried_geometry(attachment, *, object_id, measurement_id):
    # Reconstruct from ORIGINAL measured inputs to verify integrity, not from
    # already inflated dimensions. This is done once at authority construction.
    from .payload_envelope import build_envelope
    expected = build_envelope(attachment.measured_dimensions_wdh,
        attachment.t_tool_box_translation, attachment.t_tool_box_quaternion_xyzw,
        attachment.conservative.limits)
    if expected != attachment.conservative:
        raise ContractViolation('NONCANONICAL_ATTACHMENT_ENVELOPE')
    pose = attachment.conservative_pose_at_box((0.,0.,0.), (0.,0.,0.,1.))
    return PhaseGeometry(object_id, measurement_id, 'carried', 1,
        attachment.measured_dimensions_wdh, attachment.conservative.dimensions_wdh,
        *pose, attachment.digest(), (('attachment_error_model', _json(asdict(expected.limits))),))


@dataclass(frozen=True)
class PlacedGeometry:
    geometry: PhaseGeometry
    frame_id: str
    nominal_translation: tuple
    nominal_quaternion_xyzw: tuple

    def __post_init__(self):
        if type(self.geometry) is not PhaseGeometry:
            raise ContractViolation('TYPED_PHASE_GEOMETRY_REQUIRED')
        if self.frame_id not in ('world', 'container_link'):
            raise ContractViolation('EXPLICIT_CARGO_FRAME_REQUIRED')
        object.__setattr__(self, 'nominal_translation', finite_tuple(self.nominal_translation, 3, 'nominal_translation'))
        object.__setattr__(self, 'nominal_quaternion_xyzw', unit_quaternion(self.nominal_quaternion_xyzw, 'nominal_quaternion'))

    @property
    def collision_pose(self):
        return self.geometry.at_box(self.nominal_translation, self.nominal_quaternion_xyzw)

    def record(self):
        return dict(schema='placed-cargo-geometry-v1', geometry=self.geometry.record(),
            frame_id=self.frame_id, nominal_translation=self.nominal_translation,
            nominal_quaternion_xyzw=self.nominal_quaternion_xyzw)

    def state_json(self):
        """Exact complete state bytes: includes pose/frame as well as shape."""
        return _json(self.record())

    def state_digest(self):
        return hashlib.sha256(self.state_json().encode()).hexdigest()

    def update_record(self, operation_id):
        geometry = self.geometry.record()
        geometry.pop('digest')
        return dict(schema='cargo-state-update-v2', operation_id=operation_id,
                    state_json=self.state_json(), state_digest=self.state_digest(),
                    geometry_json=_json(geometry))

    @classmethod
    def from_record(cls, data):
        if data.get('schema') != 'placed-cargo-geometry-v1':
            raise ContractViolation('PLACED_GEOMETRY_SCHEMA_MISMATCH')
        return cls(PhaseGeometry.from_record(data['geometry']), data['frame_id'],
                   data['nominal_translation'], data['nominal_quaternion_xyzw'])

    def transformed(self, frame_id, translation, quaternion):
        return PlacedGeometry(self.geometry, frame_id,
            *compose_transform(translation, quaternion, self.nominal_translation, self.nominal_quaternion_xyzw))

    def assert_collision_box(self, *, dimensions, translation, quaternion, frame_id):
        # Quaternion sign is the only orientation alias accepted. Tolerance is
        # numerical representation, not a physical or safety error allowance.
        expected_p, expected_q = self.collision_pose
        q = unit_quaternion(quaternion, 'collision_quaternion')
        mismatch = (frame_id != self.frame_id
            or any(abs(a-b) > 1e-10 for a,b in zip(positive_dimensions(dimensions, 'collision_dimensions'),
                                                   self.geometry.collision_dimensions_wdh))
            or any(abs(a-b) > 1e-10 for a,b in zip(finite_tuple(translation, 3, 'collision_translation'), expected_p))
            or min(sum((a-b)**2 for a,b in zip(q,expected_q)), sum((a+b)**2 for a,b in zip(q,expected_q))) > 1e-20)
        if mismatch:
            raise ContractViolation('COLLISION_SHAPE_AUTHORITY_MISMATCH')
