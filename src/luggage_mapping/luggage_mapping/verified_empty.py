"""Typed entry-survey authorization; no map writes, motion or ROS at import."""
from dataclasses import asdict, dataclass, fields
import json
import math


@dataclass(frozen=True)
class VerifiedEmptyRegion:
    verification_id: str
    container_instance_id: str
    geometry_hash: str
    structure_model_sha256: str
    scene_revision: str
    calibration_sha256: str
    source_sha256: str
    verified_by: str
    source_kind: str
    clock_domain: str
    acquired_stamp_ns: int
    expires_stamp_ns: int
    begin_container: tuple
    end_container: tuple
    uncertainty_m: float

    def __post_init__(self):
        for value in (self.verification_id, self.container_instance_id, self.scene_revision, self.verified_by):
            if not isinstance(value, str) or not value.strip() or len(value) > 256:
                raise ValueError('INVALID_VERIFICATION_IDENTITY')
        for value in (self.geometry_hash, self.structure_model_sha256, self.calibration_sha256, self.source_sha256):
            if (not isinstance(value, str) or len(value) != 64
                    or any(c not in '0123456789abcdef' for c in value)):
                raise ValueError('INVALID_VERIFICATION_SOURCE_HASH')
        if self.clock_domain != 'ros' or self.source_kind not in ('survey', 'operator_and_scan'):
            raise ValueError('VERIFICATION_SCAN_SOURCE_REQUIRED')
        if (type(self.acquired_stamp_ns) is not int or type(self.expires_stamp_ns) is not int
                or not 0 < self.acquired_stamp_ns < self.expires_stamp_ns < 2**63):
            raise ValueError('INVALID_VERIFICATION_TIME')
        for name in ('begin_container', 'end_container'):
            value = getattr(self, name)
            if (not isinstance(value, (tuple, list)) or len(value) != 3
                    or any(isinstance(v, bool) or not isinstance(v, (int, float))
                           or not math.isfinite(v) for v in value)):
                raise ValueError('INVALID_VERIFIED_REGION')
            object.__setattr__(self, name, tuple(map(float, value)))
        u = self.uncertainty_m
        if (isinstance(u, bool) or not isinstance(u, (int, float)) or not math.isfinite(u) or u < 0
                or any(a+2*u >= b for a, b in zip(self.begin_container, self.end_container))):
            raise ValueError('INVALID_VERIFIED_REGION')

    @classmethod
    def from_record(cls, record):
        metadata = dict(schema='verified_empty_region_v1', frame_id='container_link', length_unit='m')
        names = {f.name for f in fields(cls)}
        if set(record) != names | metadata.keys() or any(record[k] != v for k, v in metadata.items()):
            raise ValueError('VERIFICATION_SCHEMA_MISMATCH')
        return cls(**{k: record[k] for k in names})

    def record(self):
        return dict(schema='verified_empty_region_v1', frame_id='container_link', length_unit='m', **asdict(self))

    def to_message(self):
        from uld_occ_observer.msg import VerifiedEmptyRegion as Message
        values = asdict(self)
        values['begin_container'] = list(self.begin_container)
        values['end_container'] = list(self.end_container)
        values['uncertainty_m'] = float(self.uncertainty_m)
        return Message(schema_version=1, frame_id='container_link', length_unit='m', **values)

    def admit_session(self, *, scene_revision, geometry_hash, now_ns):
        if self.scene_revision != scene_revision or self.geometry_hash != geometry_hash:
            raise ValueError('VERIFICATION_SESSION_MISMATCH')
        if not self.acquired_stamp_ns <= now_ns < self.expires_stamp_ns:
            raise ValueError('VERIFICATION_NOT_CURRENT')


def load_verified_empty(path):
    from pathlib import Path
    return VerifiedEmptyRegion.from_record(json.loads(Path(path).read_bytes()))
