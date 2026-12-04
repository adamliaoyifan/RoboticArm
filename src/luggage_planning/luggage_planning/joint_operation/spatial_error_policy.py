"""Spatial-error sources and request-bound evidence; no map mutation.

An engineering assumption is explicit configuration, not a calibration result.
Both sources feed the same full-cell clearance algorithm in every environment.
"""
from dataclasses import asdict, dataclass
import hashlib
import json
import math
from pathlib import Path

@dataclass(frozen=True)
class SpatialFreeErrorModel:
    """Explicit calibration authority; collision margins cannot substitute."""
    scene_revision: str
    geometry_hash: str
    config_digest: str
    epoch: str
    clock_domain: str
    sensor_ids: tuple
    error_bound_xyz_m: tuple
    valid_from_stamp_ns: int
    valid_until_stamp_ns: int
    calibration_artifacts: tuple
    method: str = 'bounded_full_cell_clearance_v1'

    def __post_init__(self):
        if self.method != 'bounded_full_cell_clearance_v1':
            raise ValueError('FULL_CELL_SPATIAL_CALIBRATION_REQUIRED')
        for field in ('scene_revision','geometry_hash','config_digest','epoch','clock_domain'):
            if not isinstance(getattr(self,field),str) or not getattr(self,field):
                raise ValueError('SPATIAL_CALIBRATION_IDENTITY_REQUIRED')
        object.__setattr__(self,'sensor_ids',tuple(self.sensor_ids))
        object.__setattr__(self,'error_bound_xyz_m',tuple(self.error_bound_xyz_m))
        object.__setattr__(self,'calibration_artifacts',tuple(tuple(row) for row in self.calibration_artifacts))
        if (not self.sensor_ids or len(set(self.sensor_ids)) != len(self.sensor_ids)
                or any(not isinstance(name,str) or not name for name in self.sensor_ids)
                or len(self.error_bound_xyz_m)!=3
                or any(isinstance(v,bool) or not math.isfinite(v) or v<0 for v in self.error_bound_xyz_m)
                or type(self.valid_from_stamp_ns) is not int or type(self.valid_until_stamp_ns) is not int
                or not 0<=self.valid_from_stamp_ns<self.valid_until_stamp_ns
                or not self.calibration_artifacts
                or any(len(row)!=2 or not row[0] or len(row[1])!=64 for row in self.calibration_artifacts)):
            raise ValueError('BOUNDED_SPATIAL_CALIBRATION_REQUIRED')

    @classmethod
    def load(cls,path):
        root=Path(path);record=json.loads(root.read_text())
        if record.pop('schema',None)!='settled-free-space-calibration-v1':
            raise ValueError('SPATIAL_CALIBRATION_SCHEMA_MISMATCH')
        value=cls(**record)
        for name,digest in value.calibration_artifacts:
            artifact=Path(name)
            if not artifact.is_absolute():artifact=root.parent/artifact
            if hashlib.sha256(artifact.read_bytes()).hexdigest()!=digest:
                raise ValueError('SPATIAL_CALIBRATION_ARTIFACT_MISMATCH')
        return value

    def admits(self,source,receipts):
        return (all(str(getattr(source,key))==str(getattr(self,key)) for key in (
            'scene_revision','geometry_hash','config_digest','epoch','clock_domain'))
            and bool(receipts) and all(row.sensor_id in self.sensor_ids
                and self.valid_from_stamp_ns<=row.input_stamp_ns<=self.valid_until_stamp_ns for row in receipts))


def _digest(value):
    return hashlib.sha256(json.dumps(value,sort_keys=True,separators=(',', ':'),allow_nan=False).encode()).hexdigest()


def _receipt_ids(receipts):
    return tuple((row.sensor_id, row.input_stamp_ns, getattr(row,'observation_id','')) for row in receipts)


@dataclass(frozen=True)
class SpatialErrorPolicy:
    version: int
    source_type: str
    frame_id: str
    error_bound_xyz_m: tuple
    sensor_ids: tuple
    declaration: str

    def __post_init__(self):
        if (type(self.version) is not int or self.version != 1
                or self.source_type != 'engineering_assumption' or self.frame_id != 'container_link'):
            raise ValueError('EXPLICIT_CONTAINER_SPATIAL_ASSUMPTION_REQUIRED')
        bounds=tuple(self.error_bound_xyz_m);sensors=tuple(self.sensor_ids)
        if (len(bounds)!=3 or any(type(v) not in (float,int) or not math.isfinite(v) or v<0 for v in bounds)
                or not sensors or len(set(sensors))!=len(sensors)
                or any(not isinstance(v,str) or not v.strip() for v in sensors)
                or not isinstance(self.declaration,str) or not self.declaration.strip()):
            raise ValueError('INVALID_SPATIAL_ERROR_POLICY')
        object.__setattr__(self,'error_bound_xyz_m',tuple(float(v) for v in bounds))
        object.__setattr__(self,'sensor_ids',sensors)

    def digest(self):
        return _digest(dict(schema='spatial-error-policy-v1',**asdict(self)))

    @classmethod
    def load(cls,path):
        record=json.loads(Path(path).read_text())
        if record.pop('schema',None)!='spatial-error-policy-v1':
            raise ValueError('SPATIAL_POLICY_SCHEMA_MISMATCH')
        return cls(**record)

    def bind(self,source,temporal):
        from luggage_mapping.source import OperationMapSource
        if type(source) is not OperationMapSource:
            raise ValueError('TYPED_SPATIAL_SOURCE_REQUIRED')
        if temporal is None or not temporal.qualified or not temporal.receipts:
            return None
        return EngineeringSpatialBound(self,source,_receipt_ids(temporal.receipts),temporal.window_sha256)


@dataclass(frozen=True)
class EngineeringSpatialBound:
    policy: SpatialErrorPolicy
    source: object
    receipt_ids: tuple
    temporal_window_sha256: str

    def __post_init__(self):
        from luggage_mapping.source import OperationMapSource
        if (type(self.policy) is not SpatialErrorPolicy or type(self.source) is not OperationMapSource
                or not self.receipt_ids or len(self.temporal_window_sha256)!=64
                or any(c not in '0123456789abcdef' for c in self.temporal_window_sha256)):
            raise ValueError('INVALID_ENGINEERING_SPATIAL_BINDING')

    @property
    def error_bound_xyz_m(self):
        return self.policy.error_bound_xyz_m

    def admits(self,source,receipts):
        return (source==self.source and bool(receipts) and _receipt_ids(receipts)==self.receipt_ids
            and all(row.sensor_id in self.policy.sensor_ids
                and type(row.input_stamp_ns) is int
                and 0<row.input_stamp_ns<=source.last_integrated_stamp_ns for row in receipts))


def spatial_source_type(model):
    if type(model) is EngineeringSpatialBound:return 'engineering_assumption'
    if type(model) is SpatialFreeErrorModel:return 'calibrated'
    return 'none'


def load_spatial_sources(*,policy_file,calibration_file,canonical):
    """One shared entrypoint for simulation and hardware runtime owners."""
    if policy_file and calibration_file:
        raise ValueError('CONFLICTING_SPATIAL_ERROR_SOURCES')
    if (policy_file or calibration_file) and not canonical:
        raise ValueError('SETTLED_SPATIAL_SOURCE_REQUIRES_CANONICAL_MODE')
    policy=SpatialErrorPolicy.load(policy_file) if policy_file else None
    calibration=SpatialFreeErrorModel.load(calibration_file) if calibration_file else None
    return policy,calibration


def phase_geometry_parameters(search_mode,policy_file='',calibration_file=''):
    """Identical launch-time policy selection for real and simulated cells."""
    if search_mode not in ('legacy','shared','joint','batched','canonical'):
        raise ValueError('UNKNOWN_SEARCH_MODE')
    if policy_file=='builtin_1cm':
        from ament_index_python.packages import get_package_share_directory
        policy_file=str(Path(get_package_share_directory('luggage_planning'))/'config/settled_spatial_error_1cm.json')
    canonical=search_mode=='canonical'
    load_spatial_sources(policy_file=policy_file,calibration_file=calibration_file,canonical=canonical)
    return dict(canonical_phase_geometry=canonical,settled_geometry_policy_file=str(policy_file),
                settled_geometry_calibration_file=str(calibration_file))


