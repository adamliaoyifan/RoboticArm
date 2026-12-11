"""Immutable measured-map provenance retained by the preparation owner.

This describes the original planning input. It is not permission to execute
against an older map; the consumer must check a fresh source and native path.
"""
from dataclasses import dataclass, fields
import re

from luggage_mapping.admission import (
    BACKEND_GRID_G, BACKEND_OBSERVER_O, normalize_epoch,
)


PRODUCER_BACKENDS = {'observer': BACKEND_OBSERVER_O, 'grid_g': BACKEND_GRID_G}


def source_lifecycle_progress(original, current):
    """Same map authority, monotonic acquisition; never content equivalence.

    The port must independently admit VALID state and acquisition age. Consumers
    still check their static world and frozen observation, and certify each
    execution leg against a fresh complete map before starting motion.
    """
    fixed = ('producer', 'scene_revision', 'geometry_hash', 'epoch', 'config_digest',
             'clock_domain', 'validity_generation', 'initialization_id', 'declared_by',
             'initialization_stamp_ns', 'verified_empty_sha256')
    advancing = ('map_revision', 'observed_revision', 'last_integrated_stamp_ns')
    return (type(original) is OperationMapSource and type(current) is OperationMapSource
        and all(getattr(original, key) == getattr(current, key) for key in fixed)
        and all(getattr(original, key) <= getattr(current, key) for key in advancing))


def same_planning_source_identity(left, right):
    """Compare planning identity fields of two OperationMapSource values.

    The explicit field list below includes map_revision and content_sha256,
    but excludes observed_revision and last_integrated_stamp_ns. Repeated
    observations can therefore match without renewing the retained evidence.
    Both inputs must have the exact OperationMapSource type; otherwise False.

    This is a provenance comparison, not a native volume/surface comparison or
    a freshness check. Use snapshot.same_native_collision_content for native
    content; callers still admit age and execution authority separately.
    """
    names = ('producer', 'scene_revision', 'geometry_hash', 'epoch', 'map_revision',
        'config_digest', 'clock_domain', 'validity_generation', 'content_sha256',
        'initialization_id', 'declared_by', 'initialization_stamp_ns', 'verified_empty_sha256')
    return (type(left) is OperationMapSource and type(right) is OperationMapSource
        and all(getattr(left, name) == getattr(right, name) for name in names))


@dataclass(frozen=True)
class OperationMapSource:
    scene_revision: str
    geometry_hash: str
    epoch: str
    map_revision: int
    observed_revision: int
    last_integrated_stamp_ns: int
    config_digest: str
    clock_domain: str
    validity_generation: int
    content_sha256: str
    initialization_id: str = ""
    declared_by: str = ""
    initialization_stamp_ns: int = 0
    producer: str = 'observer'
    verified_empty_sha256: str = ''

    def __post_init__(self):
        if (not isinstance(self.verified_empty_sha256, str) or
                (self.verified_empty_sha256 and not re.fullmatch('[0-9a-f]{64}', self.verified_empty_sha256))):
            raise ValueError('INVALID_VERIFIED_EMPTY_AUTHORITY')
        if self.producer not in PRODUCER_BACKENDS:
            raise ValueError('INVALID_OPERATION_MAP_PRODUCER')
        epoch = normalize_epoch(self.epoch, PRODUCER_BACKENDS[self.producer])
        if not epoch or (self.producer == 'observer' and epoch == '0'):
            raise ValueError('INVALID_OPERATION_MAP_EPOCH')
        # Accept legacy O integers only at construction; immutable identities
        # and the operation wire always retain a backend-qualified string.
        object.__setattr__(self, 'epoch', epoch)
        initialized = (bool(self.initialization_id) and bool(self.declared_by)
                       and type(self.initialization_stamp_ns) is int
                       and 0 < self.initialization_stamp_ns < 2**63)
        if (bool(self.initialization_id or self.declared_by or self.initialization_stamp_ns) != initialized):
            raise ValueError('INVALID_OPERATION_INITIAL_CONDITION')
        if (type(self.observed_revision) is not int or self.observed_revision < 0
                or self.observed_revision >= 2**64
                or (self.observed_revision == 0 and not initialized)):
            raise ValueError('INVALID_OPERATION_MAP_PROVENANCE')
        if (not self.scene_revision or not self.geometry_hash or self.clock_domain != 'ros'
                or any(type(v) is not int or not 0 < v < 2**64 for v in
                       (self.map_revision, self.validity_generation))
                or type(self.last_integrated_stamp_ns) is not int
                or not (0 <= self.last_integrated_stamp_ns < 2**63)
                or (self.last_integrated_stamp_ns == 0 and not initialized)
                or ((self.observed_revision == 0) != (self.last_integrated_stamp_ns == 0))
                or any(not re.fullmatch('[0-9a-f]{64}', v)
                       for v in (self.config_digest, self.content_sha256))):
            raise ValueError('INVALID_OPERATION_MAP_PROVENANCE')


@dataclass(frozen=True)
class OperationMapRefresh:
    """Original issuance plus a separately captured current measured source.

    This permits native checking, never execution by itself. The surface hash
    joins the complete immutable surface/volume capture to its private scene.
    """
    original: OperationMapSource
    current: OperationMapSource
    surface_record_sha256: str

    def admits(self, identity, snapshot):
        if (type(self.original) is not OperationMapSource
                or type(self.current) is not OperationMapSource):
            return False
        a, b = self.original, self.current
        # Empty-region authority is changing map content within the immutable
        # owner configuration, not a new robot/container calibration. Release
        # and expiry may withdraw it. This object permits a FRESH native check;
        # it never makes an old certificate current or authorizes execution.
        fixed = ('producer', 'scene_revision', 'geometry_hash', 'epoch', 'config_digest',
                 'clock_domain', 'validity_generation', 'initialization_id', 'declared_by', 'initialization_stamp_ns')
        return (all(getattr(a, k) == getattr(b, k) for k in fixed)
            and (a.scene_revision, a.geometry_hash, a.map_revision) ==
                (identity.scene_revision, identity.geometry_hash, identity.map_revision)
            and (b.scene_revision, b.geometry_hash, b.map_revision) ==
                (snapshot.scene_revision, snapshot.geometry_hash, snapshot.map_revision)
            and b.map_revision >= a.map_revision and b.observed_revision >= a.observed_revision
            and b.last_integrated_stamp_ns >= a.last_integrated_stamp_ns
            and bool(re.fullmatch('[0-9a-f]{64}', self.surface_record_sha256))
            and snapshot.surface_content_hash == self.surface_record_sha256)


def map_source_to_message(source):
    from luggage_msgs.msg import OperationMapSourceV2
    result = OperationMapSourceV2()
    if source is not None:
        if type(source) is not OperationMapSource:
            raise ValueError('TYPED_OPERATION_MAP_SOURCE_REQUIRED')
        result.bound = True
        for field in fields(source):
            value = getattr(source, field.name)
            if field.name == 'verified_empty_sha256' and not hasattr(result, field.name):
                if value: raise ValueError('VERIFIED_EMPTY_INTERFACES_REBUILD_REQUIRED')
                continue
            setattr(result, field.name, value)
    return result


def map_source_from_message(message):
    if not message.bound or message.producer not in PRODUCER_BACKENDS:
        raise ValueError('BOUND_OPERATION_MAP_SOURCE_REQUIRED')
    return OperationMapSource(**{f.name: getattr(message, f.name, '') if f.name == 'verified_empty_sha256'
                                else getattr(message, f.name) for f in fields(OperationMapSource)})
