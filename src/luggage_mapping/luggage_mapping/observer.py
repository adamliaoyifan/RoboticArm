"""Read-only O snapshot adapter: one lease for surface and volume.

Owner configuration bytes pin resolution and hull; its native digest contract
detects an accidental pairing with another observer. No G confirmation flags
are invented. All RPCs use the caller's one deadline and single-flight port.
"""
from collections import Counter
from concurrent.futures import Future
from dataclasses import asdict, dataclass, replace
from contextlib import contextmanager
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import threading
import time

import yaml

from luggage_description.cargo_grid_contract import MAX_VOLUME_CELLS
from luggage_description.container_geometry import normalize_descriptor
from luggage_mapping.configuration import ElevationConfig
from luggage_mapping.source import OperationMapSource
from luggage_mapping.evidence_age import acquisition_age_admitted
# Compatibility names; snapshot ownership is backend-neutral.
from luggage_mapping.snapshot import (
    MapVolume as ObserverVolume, MapSnapshot as ObserverSnapshot, same_native_collision_content,
)
from luggage_mapping.surface import (
    ConfirmedSurface, DiscrepancyReceipt, ELEVATION_FIELDS, elevation_columns, freeze,
    require_elevation_binding,
)
from luggage_mapping.regions import CellBlock, CellRegion, NativeGrid
from luggage_mapping.admission import BACKEND_OBSERVER_O, normalize_epoch

DEFAULT_OBSERVER_MAX_AGE_MS = 1000


@dataclass(frozen=True)
class ObserverConfiguration:
    descriptor_json: bytes
    resolution_m: float
    config_digest: str
    dimensions_xyz: tuple
    structure_model_sha256: str = ''
    measured_top: bool = False
    lidar_floor_range_error_m: float = 0.
    elevation_stats: ElevationConfig = ElevationConfig()

    @classmethod
    def load(cls, geometry_file, config_file):
        geometry_bytes, config_bytes = Path(geometry_file).read_bytes(), Path(config_file).read_bytes()
        envelope, config = yaml.safe_load(geometry_bytes), yaml.safe_load(config_bytes)
        canonical = envelope['descriptor_json'].encode()
        if (envelope['schema'] != 'uld_geometry_export_v1'
                or hashlib.sha256(canonical).hexdigest() != envelope['descriptor_sha256']):
            raise ValueError('OBSERVER_GEOMETRY_ARTIFACT_CORRUPT')
        descriptor = json.loads(canonical)
        if normalize_descriptor(descriptor).descriptor() != descriptor:
            raise ValueError('OBSERVER_NORMALIZED_GEOMETRY_REQUIRED')
        allowed = {'resolution_m', 'depth_z_min_m', 'depth_z_max_m', 'clock_domain',
                   'discretize_endpoints', 'structure_file', 'structure_sha256',
                   'scene_revision', 'calibration_sha256', 'verification_history_file',
                   'cargo_support_z_max_m', 'lidar_floor_range_error_m', 'prob_hit', 'prob_miss', 'occupancy_threshold',
                   'occupancy_free_threshold', 'clamping_min', 'clamping_max', 'free_ray_pullback_m',
                   'lidar_free_ray_pullback_m', 'lidar_local_surface', 'lidar_ray_policy',
                   'elevation_stats'}
        if type(config.get('lidar_local_surface', False)) is not bool:
            raise ValueError('INVALID_LIDAR_LOCAL_SURFACE')
        policy = config.get('lidar_ray_policy', 'recorded')
        if policy not in ('recorded', 'bounded_surface'):
            raise ValueError('INVALID_LIDAR_RAY_POLICY')
        if policy == 'bounded_surface':
            if config.get('lidar_local_surface', False):
                raise ValueError('CONFLICTING_LIDAR_SURFACE_POLICIES')
            if config.get('discretize_endpoints', False):
                raise ValueError('RAY_POLICY_REQUIRES_MEASURED_ENDPOINTS')
        margin = config.get('lidar_free_ray_pullback_m', 0.)
        if type(margin) not in (float, int) or not math.isfinite(margin) or margin < 0:
            raise ValueError('INVALID_FREE_RAY_PULLBACK')
        resolution = float(config['resolution_m'])
        floor_error = config.get('lidar_floor_range_error_m', 0.)
        if 'lidar_floor_range_error_m' in config and (
                type(floor_error) not in (float, int) or not 0. < floor_error < resolution
                or policy != 'bounded_surface'):
            raise ValueError('INVALID_LIDAR_FLOOR_RANGE_ERROR')
        if (set(config)-allowed or config['clock_domain'] != 'ros'
                or not math.isfinite(resolution) or resolution <= 0):
            raise ValueError('OBSERVER_CONFIGURATION_INVALID')
        # Match UldDomain's exact ceil; an epsilon can silently drop its last
        # voxel layer for a floating-point extent just above an integer.
        dimensions = tuple(math.ceil(v/resolution) for v in
            (descriptor['length'], descriptor['width'], descriptor['ceiling_z']-descriptor['floor_z']))
        if min(dimensions) <= 0 or math.prod(dimensions) > MAX_VOLUME_CELLS:
            raise ValueError('OBSERVER_VOLUME_CONTRACT_LIMIT')
        identity_bytes = config_bytes
        if 'occupancy_free_threshold' in config:
            import re
            free = float(config['occupancy_free_threshold'])
            occupied = float(config.get('occupancy_threshold', .5))
            minimum = float(config.get('clamping_min', .1192))
            if not math.isfinite(free) or not minimum <= free <= occupied:
                raise ValueError('INVALID_OCCUPANCY_MODEL')
            if free == occupied:
                identity_bytes, count = re.subn(
                    rb'(^|\n)[ \t]*occupancy_free_threshold[ \t]*:[^\n]*(\n|$)',
                    rb'\1', identity_bytes)
                if count != 1:
                    raise ValueError('FREE_THRESHOLD_REQUIRES_DEDICATED_CONFIG_LINE')
        digest = hashlib.sha256(geometry_bytes+b'\n'+identity_bytes+b'\nprobability-profile-v1').hexdigest()
        structure_model_sha256 = ''
        if ('structure_file' in config) != ('structure_sha256' in config):
            raise ValueError('STRUCTURE_FILE_AND_HASH_REQUIRED')
        if 'structure_file' in config:
            from luggage_description.container_structure import ContainerStructure
            path = Path(config['structure_file'])
            if not str(config['structure_file']).strip():
                raise ValueError('STRUCTURE_FILE_UNAVAILABLE')
            if not path.is_absolute():
                path = Path(config_file).parent/path
            structure_bytes = path.read_bytes()
            if hashlib.sha256(structure_bytes).hexdigest() != config['structure_sha256']:
                raise ValueError('STRUCTURE_ARTIFACT_CORRUPT')
            projection = json.loads(structure_bytes)
            structure = ContainerStructure.from_record(json.loads(projection['model_json']))
            structure_model_sha256 = structure.sha256
            origin = [-descriptor['length']/2, -descriptor['width']/2, descriptor['floor_z']]
            if (projection['schema'] != 'uld_structure_grid_v1'
                    or projection['frame_id'] != 'container_link'
                    or projection['geometry_hash'] != descriptor['geometry_hash']
                    or structure.sha256 != projection['model_sha256']
                    or json.loads(structure.record_json)['geometry_hash'] != descriptor['geometry_hash']
                    or projection['container_instance_id'] != json.loads(structure.record_json)['container_instance_id']
                    or projection['origin_container'] != origin
                    or projection['dimensions_xyz'] != list(dimensions)
                    or projection['resolution_m'] != resolution):
                raise ValueError('STRUCTURE_IDENTITY_MISMATCH')
            digest = hashlib.sha256(digest.encode()+b'\nstructure-grid-v1\n'+structure_bytes).hexdigest()
        if ('scene_revision' in config) != ('calibration_sha256' in config):
            raise ValueError('VERIFICATION_DEPLOYMENT_CONTEXT_REQUIRED')
        if 'scene_revision' in config:
            calibration = config['calibration_sha256']
            if ('structure_file' not in config or not config['scene_revision']
                    or not isinstance(calibration, str) or len(calibration) != 64
                    or any(c not in '0123456789abcdef' for c in calibration)):
                raise ValueError('VERIFICATION_DEPLOYMENT_CONTEXT_REQUIRED')
        return cls(canonical, resolution, digest, dimensions, structure_model_sha256,
                   policy == 'bounded_surface', floor_error,
                   ElevationConfig.parse(config.get('elevation_stats', {})))

    def descriptor(self):
        return json.loads(self.descriptor_json)


IDENTITY_FIELDS = ('epoch', 'map_revision', 'observed_revision', 'last_integrated_stamp_ns',
                   'geometry_hash', 'config_digest', 'clock_domain',
                   'initialization_id', 'declared_by', 'initialization_stamp_ns', 'verified_empty_sha256')
# A lease page must match IDENTITY_FIELDS exactly. A later lease may contain
# repeated observations of unchanged content: O advances map_revision for every
# changed CellValue, including known/unknown, occupancy and log-odds changes.
CONTENT_VERSION_FIELDS = ('epoch', 'map_revision', 'geometry_hash', 'config_digest', 'clock_domain',
                   'initialization_id', 'declared_by', 'initialization_stamp_ns', 'verified_empty_sha256')
# ReadCells/ReadSurface owner transport maximum, not a spatial coverage limit.
OBSERVER_PAGE_CELLS = 65536


def identity_record(identity):
    optional = dict(initialization_id='', declared_by='', initialization_stamp_ns=0, verified_empty_sha256='')
    return {name: getattr(identity, name, optional[name]) if name in optional else getattr(identity, name)
            for name in IDENTITY_FIELDS}


def normalize_identity(identity):
    return dict(dict(initialization_id='', declared_by='', initialization_stamp_ns=0, verified_empty_sha256=''), **identity)


def declaration_only(identity):
    return (bool(identity.get('initialization_id')) and bool(identity.get('declared_by'))
            and identity.get('initialization_stamp_ns', 0) > 0
            and identity['observed_revision'] == 0 and identity['last_integrated_stamp_ns'] == 0)


def lease_age_admitted(lease, max_age_ms, *, static_environment=False):
    return ((static_environment or not lease.stale) and acquisition_age_admitted(
        lease.age_ns, max_age_ms, static_environment=static_environment,
        declaration_only=declaration_only(identity_record(lease.identity))))


class ObservationPageHandleLost(ValueError):
    """The owner no longer holds the snapshot. Discard every page of this read."""


class ObservationSnapshotStale(ValueError):
    """GetSnapshot refused the acquisition age of the selected revision."""


class ObservationSnapshotPressure(ValueError):
    """GetSnapshot could not retain another handle or revision."""


def can_retry_handle_loss(*, attempt, expected_revision, deadline):
    """Allow one restart when the caller accepts the latest revision."""
    return attempt == 0 and expected_revision is None and time.monotonic() < deadline


def admit_response(response, identity, generation, *, cross_layer=False):
    if (response.status != 'OK' or identity_record(response.identity) != normalize_identity(identity)
            or response.validity.state != 'VALID' or response.validity.epoch != identity['epoch']
            or response.validity.generation != generation):
        if cross_layer:
            raise ValueError('CROSS_LAYER_REVISION_MISMATCH')
        raise ValueError('OBSERVER_RESPONSE_IDENTITY_OR_VALIDITY_MISMATCH')


def _refusal_validity_matches(stamp, identity, generation):
    from uld_occ_observer.msg import ValidityStamp
    return stamp == ValidityStamp() or (stamp.state == 'VALID' and stamp.epoch == identity['epoch']
                                        and stamp.generation == generation and generation > 0)


def expired_handle(response, identity, generation):
    """Repository lookup fails before the owner fills any page or cargo fields."""
    if response.status != 'INVALID_OR_EXPIRED_HANDLE':
        return False
    # The elevation exception handler also stamps the current validity.
    stamp = response.validity
    if (response != type(response)(status=response.status, validity=stamp)
            or not _refusal_validity_matches(stamp, identity, generation)):
        raise ValueError('OBSERVER_RESPONSE_IDENTITY_OR_VALIDITY_MISMATCH')
    return True


def matches_configuration(current, config):
    return (current.geometry_hash == config.descriptor()['geometry_hash']
            and current.config_digest == config.config_digest and current.clock_domain == 'ros')


def capture_validity_error(current, config, epoch, generation):
    """GetValidity latches the transition, so its revisions may predate the lease."""
    if current.state != 'VALID':
        return 'INSUFFICIENT_OBSERVATION:OWNER_NO_LONGER_VALID'
    if not matches_configuration(current, config):
        return 'OBSERVED_ONLY_CONFIGURATION_MISMATCH'
    if str(current.epoch) != str(epoch):
        return 'OBSERVED_ONLY_EPOCH_CHANGED'
    if current.generation != generation:
        return 'OBSERVED_ONLY_VALIDITY_CHANGED'
    return None


def release_acknowledged(response):
    return response is not None and response.status == 'OK'


@dataclass(frozen=True)
class LeaseIdentity:
    handle: str
    identity: dict
    generation: int
    age_ns: int

    @classmethod
    def from_response(cls, lease):
        return cls(lease.handle, identity_record(lease.identity), lease.validity.generation, lease.age_ns)

    @property
    def query_time_ns(self):
        # SnapshotRepository reports the exact difference from evidence_stamp().
        key = 'initialization_stamp_ns' if declaration_only(self.identity) else 'last_integrated_stamp_ns'
        return self.identity[key] + self.age_ns


@dataclass
class CaptureRetry:
    """One discarded lease per logical capture, including any acquisition polls."""
    discarded: LeaseIdentity | None = None

    def check_replacement(self, lease):
        if self.discarded is None:
            return
        previous = self.discarded
        if lease.status in ('STALE', 'SNAPSHOT_PRESSURE'):
            # A refusal allocates no lease and cannot reset the retry budget.
            from uld_occ_observer.msg import SnapshotIdentity
            if (lease.handle or lease.identity != SnapshotIdentity()
                    or not _refusal_validity_matches(lease.validity, previous.identity, previous.generation)):
                raise ValueError('OBSERVER_RESPONSE_IDENTITY_OR_VALIDITY_MISMATCH')
            return
        replacement = LeaseIdentity.from_response(lease)
        admit_response(lease, replacement.identity, previous.generation)
        advancing = ('map_revision', 'observed_revision', 'last_integrated_stamp_ns')
        if (not lease.handle or lease.handle == previous.handle
                or replacement.query_time_ns < previous.query_time_ns
                or not all(replacement.identity[k] >= v if k in advancing else replacement.identity[k] == v
                           for k, v in previous.identity.items())):
            raise ValueError('OBSERVER_RESPONSE_IDENTITY_OR_VALIDITY_MISMATCH')


def _owner_bridge():
    # O ships the canonical pure converters alongside its executable. Resolve
    # its ament-owned file explicitly; do not require a script-dir PYTHONPATH.
    from ament_index_python.packages import get_package_prefix
    path = Path(get_package_prefix('uld_occ_observer'))/'lib/uld_occ_observer/occ_surface_bridge.py'
    spec = importlib.util.spec_from_file_location('_operation_observer_bridge', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def elevation_consistency(record, volume, layer, policy):
    """Reject support locally, keeping both raw measurements and OCC untouched."""
    nx, ny, nz = volume.dimensions_xyz
    floor = volume.origin_container[2]
    resolution = volume.resolution_m
    stride = nx * ny
    band = policy.consistency_band_m + 1e-9  # Inclusive faces despite metre roundoff.
    watermark = volume.source.last_integrated_stamp_ns

    def sensor_occupied(index):
        return (volume.active[index] and volume.states[index] == 2
                and volume.evidence_sources[index] == 1)

    def within_top_band(i, mean, top):
        if top is None:
            return False
        # Invert assemble_snapshot's upper face. The ceiling can shorten
        # the last voxel without moving its lower face off the native grid.
        top_cell = min(nz - 1, math.ceil((top - floor) / resolution - 1e-9) - 1)
        return (top_cell >= 0 and sensor_occupied(top_cell*stride + i)
                and floor + top_cell*resolution - band <= mean <= top + band)

    mask = list(layer['valid'])
    reasons = Counter()
    for i, valid in enumerate(mask):
        if not valid:
            continue
        age = watermark - layer['last_stamp_ns'][i]
        mean = layer['mean_z_container'][i]
        cell = min(nz-1, math.floor((mean-floor)/resolution))
        index = cell*stride + i
        top = record['surface_z_container'][i % nx][i // nx]
        if age < 0 or age > policy.max_age_ms * 1_000_000:
            reason = 'STALE'
        # The continuous mean can cross a voxel face while the sensor hit
        # remains on the other side. Only that face's neighbour can back it.
        elif not (sensor_occupied(index)
                  or (cell > 0 and mean <= floor + cell*resolution + band
                      and sensor_occupied(index - stride))
                  or (cell + 1 < nz and mean >= floor + (cell+1)*resolution - band
                      and sensor_occupied(index + stride))):
            if not volume.active[index] or volume.states[index] == 0:
                reason = 'UNKNOWN'
            elif volume.states[index] == 1:
                reason = 'FREE'
            else:
                reason = 'NON_SENSOR'
        elif not within_top_band(i, mean, top):
            reason = 'OUTSIDE_BAND'
        else:
            continue
        mask[i] = False
        reasons[reason] += 1
    return mask, DiscrepancyReceipt.build(layer, mask, dict(reasons))


def cell_page_shape_matches(page):
    """ReadCells carries one source and one log-odds value per state, including unknowns."""
    return len(page.states) == len(getattr(page, 'evidence_sources', ())) == len(getattr(page, 'log_odds', ()))


def surface_page_columns(page):
    fields = ('x', 'y', 'active_count', 'known_count', 'sensor_known_count', 'has_occupied', 'top_z')
    arrays = [getattr(page, field, ()) for field in fields]
    if len({len(values) for values in arrays}) != 1:
        raise ValueError('OBSERVER_SURFACE_PAGE_SHAPE')
    return [dict(zip(fields, row)) for row in zip(*arrays)]


def validate_surface_columns(config, columns, states, evidence_sources):
    """Join the owner's full surface to its x-fastest ReadCells volume."""
    nx, ny, nz = config.dimensions_xyz
    if len(columns) != nx*ny or len(states) != nx*ny*nz or len(evidence_sources) != len(states):
        raise ValueError('OBSERVER_INCOMPLETE_GRID')
    by_index = {}
    for column in columns:
        x, y = column['x'], column['y']
        if not 0 <= x < nx or not 0 <= y < ny or (x, y) in by_index:
            raise ValueError('OBSERVER_AMBIGUOUS_SURFACE_INDEX')
        values = states[x+nx*y::nx*ny]
        sources = evidence_sources[x+nx*y::nx*ny]
        active = sum(v != 3 for v in values)
        known = sum(v in (1, 2) for v in values)
        # Only source 1 is sensor evidence, including both free and occupied cells.
        sensor_known = sum(v in (1, 2) and e == 1 for v, e in zip(values, sources))
        # Programmatic columns can omit the count. Every wire page must supply it.
        if 'sensor_known_count' not in column:
            column = dict(column, sensor_known_count=sensor_known)
        occupied = any(v == 2 and e not in (3, 5) for v, e in zip(values, sources))
        # The independent surface and volume views must describe the same lease.
        if (column['active_count'] != active or column['known_count'] != known
                or column['sensor_known_count'] != sensor_known
                or column['has_occupied'] != occupied):
            raise ValueError('OBSERVER_SURFACE_VOLUME_DISAGREEMENT')
        if occupied:
            descriptor = config.descriptor()
            top = min(descriptor['ceiling_z'], descriptor['floor_z']+
                      (max(z for z,(v,e) in enumerate(zip(values,sources)) if v == 2 and e not in (3,5))+1)*config.resolution_m)
            if not math.isfinite(column['top_z']) or abs(column['top_z']-top) > 1e-8:
                raise ValueError('OBSERVER_SURFACE_TOP_DISAGREEMENT')
        by_index[x, y] = column
    return by_index


def assemble_snapshot(config, identity, generation, columns, states, *, scene_revision, request_id,
                      evidence_sources=None, cargo_geometry_json=(), cargo_sensor_free_indices=(),
                      elevation_stats_v1=None):
    """Convert only complete identity-admitted pages, preserving owner semantics."""
    from rclpy.serialization import serialize_message
    from luggage_description.frame_diagnostics import BoundaryContext
    from luggage_description.ros_frame_bindings.surfaces import surface_to_message
    nx, ny, nz = config.dimensions_xyz
    if (identity.get('config_digest') != config.config_digest
            or identity.get('geometry_hash') != config.descriptor()['geometry_hash']
            or config.elevation_stats.enabled != (elevation_stats_v1 is not None)):
        raise ValueError('CROSS_LAYER_REVISION_MISMATCH')
    if (len(columns) != nx*ny or len(states) != nx*ny*nz
            or any(v not in (0, 1, 2, 3) for v in states)):
        raise ValueError('OBSERVER_INCOMPLETE_GRID')
    if evidence_sources is None:
        if (config.elevation_stats.enabled or config.lidar_floor_range_error_m
                or config.structure_model_sha256
                or identity.get('verified_empty_sha256')):
            raise ValueError('OBSERVER_EVIDENCE_SOURCES_REQUIRED')
        evidence_sources = bytes(1 if s in (1,2) else 0 for s in states)
    evidence_sources = bytes(evidence_sources)
    if len(evidence_sources) != len(states):
        raise ValueError('OBSERVER_EVIDENCE_SOURCE_SHAPE')
    legal = {0: (0,), 1: (1,2,4), 2: (1,3,5), 3: (0,)}
    if any(e not in legal[s] for s, e in zip(states, evidence_sources)):
        raise ValueError('OBSERVER_EVIDENCE_SOURCE_STATE_MISMATCH')
    from luggage_description.payload_geometry.phase_geometry import PlacedGeometry
    cargo_geometry_json = tuple(cargo_geometry_json)
    cargo = tuple(PlacedGeometry.from_record(json.loads(row)) for row in cargo_geometry_json)
    if (any(row.frame_id != 'container_link' for row in cargo)
            or len({row.geometry.object_id for row in cargo}) != len(cargo)
            or any(e == 5 for e in evidence_sources) and not cargo):
        raise ValueError('OBSERVER_CARGO_AUTHORITY_REQUIRED')
    cargo_sensor_free_indices = tuple(cargo_sensor_free_indices)
    if (len(set(cargo_sensor_free_indices)) != len(cargo_sensor_free_indices)
            or any(type(i) is not int or not 0 <= i < len(states) or evidence_sources[i] != 5
                   for i in cargo_sensor_free_indices)):
        raise ValueError('OBSERVER_CARGO_SENSOR_PROVENANCE_MISMATCH')
    by_index = validate_surface_columns(config, columns, states, evidence_sources)
    geometry = config.descriptor()
    geometry['_resolution'] = config.resolution_m
    bridge = _owner_bridge()
    identity = dict(identity, validity_generation=generation)
    legacy = bridge.build_surface_map(by_index.values(), geometry, identity)
    if 'error' in legacy:
        raise ValueError(legacy['error'])
    if identity.get('initialization_id'):
        for x in range(nx):
            for y in range(ny):
                if legacy['state'][x][y] == 'free': legacy['confidence'][x][y] = 'initial_empty'
    record = bridge.build_surface_v2_record(legacy, geometry, identity, scene_revision, request_id)
    # Record the actual acquisition, never a query/confirmation wall time.
    record['stamp_ns'] = identity['last_integrated_stamp_ns'] or identity.get('initialization_stamp_ns', 0)
    record['time_basis'] = 'scene' if declaration_only(identity) else 'acquisition'
    # A lease request/observation is provenance, not map content. Hashing the
    # request ID (or acquisition stamp) prevents independent consumers from
    # sharing the very same map and makes repeated observations look changed.
    # Keep those fields losslessly in source/record for age and lifecycle checks.
    content_fields = ('frame_id', 'height_datum', 'origin_xy_container',
        'resolution_m', 'floor_z_container', 'ceiling_z_container',
        'surface_z_container', 'state', 'confidence')
    content_data = dict(schema='observer_planning_content_v2',
        descriptor=config.descriptor(), config_digest=config.config_digest,
        surface={key:record[key] for key in content_fields})
    if config.lidar_floor_range_error_m:
        # Floor contact also depends on sensor provenance in the bottom layer.
        content_data['floor_sources'] = list(evidence_sources[:nx*ny])
    if cargo_geometry_json:
        content_data['cargo_geometry'] = cargo_geometry_json
        content_data['evidence_sources'] = list(evidence_sources)
    content = hashlib.sha256(freeze(content_data)+bytes(states)).hexdigest()
    source = OperationMapSource(scene_revision=scene_revision, content_sha256=content, **identity)
    record['content_digest'] = content
    context = BoundaryContext('JOINT_O_OCC', 'uld_occ_observer', 'joint_operation', request_id,
        scene_revision, 'container_link', '', record['time_basis'], source.geometry_hash, source.map_revision)
    cdr = serialize_message(surface_to_message(record, context))
    metadata = dict(legacy, source='observer', acquisition_stamp_ns=source.last_integrated_stamp_ns,
                    observer_source=asdict(source))
    if config.lidar_floor_range_error_m:
        metadata['lidar_floor_range_error_m'] = config.lidar_floor_range_error_m
    if any(column.get('has_measured_top') for column in columns):
        measured = [[None]*ny for _ in range(nx)]
        for (x, y), column in by_index.items():
            if not column.get('has_measured_top'):
                continue
            z = column.get('measured_top_z')
            if (not column['has_occupied'] or z is None or not math.isfinite(z)
                    or not column['top_z']-config.resolution_m-1e-12 <= z < column['top_z']):
                raise ValueError('MEASURED_TOP_OUTSIDE_OCCUPIED_CELL')
            measured[x][y] = float(z)
        metadata['measured_top_z_container'] = measured
    digest = ''
    if elevation_stats_v1 is not None:
        if not isinstance(elevation_stats_v1, dict):
            raise ValueError('ELEVATION_GRID_MISMATCH')
        digest = elevation_stats_v1.get('evidence_digest')
        metadata.update(config_digest=config.config_digest,
                        elevation_stats_v1=dict(elevation_stats_v1),
                        elevation_evidence_digest=digest,
                        elevation_config=asdict(config.elevation_stats))
    volume = ObserverVolume(source, config.resolution_m,
        (*record['origin_xy_container'], record['floor_z_container']), config.dimensions_xyz,
        bytes(0 if v == 3 else v for v in states), tuple(v != 3 for v in states), evidence_sources,
        cargo_geometry_json, cargo_sensor_free_indices, digest)
    if elevation_stats_v1 is not None:
        require_elevation_binding(record, metadata, volume, assembling=True)
        mask, receipt = elevation_consistency(record, volume, elevation_stats_v1, config.elevation_stats)
        metadata['elevation_stats_v1']['support_valid'] = mask
        metadata['discrepancy_receipt'] = asdict(receipt)
    surface = ConfirmedSurface(freeze(record), cdr, freeze(metadata))
    return ObserverSnapshot(source, surface, volume)


class ObserverSnapshotPort:
    def __init__(self, node, *, configuration, call, prefix='/uld_occ_observer',
                 max_age_ms=DEFAULT_OBSERVER_MAX_AGE_MS,
                 recorder=None, static_environment=False, canonical_geometry=False, content_reuse=False,
                 wait_for_release=None):
        from uld_occ_observer.srv import GetSnapshot, ReadSurface, ReadCells, ReleaseSnapshot
        if type(max_age_ms) is not int or max_age_ms < 0 or type(configuration) is not ObserverConfiguration:
            raise ValueError('EXPLICIT_OBSERVER_CONFIGURATION_AND_AGE_REQUIRED')
        self.config, self.call, self.max_age_ms = configuration, call, max_age_ms
        self.node, self.prefix = node, prefix.rstrip('/')
        self._invalidate_verification_client = None
        if type(static_environment) is not bool:
            raise ValueError('STATIC_ENVIRONMENT_MUST_BE_BOOL')
        self.static_environment = static_environment
        if type(canonical_geometry) is not bool:
            raise ValueError('CANONICAL_GEOMETRY_MUST_BE_BOOL')
        self.canonical_geometry = canonical_geometry
        self.content_reuse = content_reuse
        self._page_cache = None
        self.page_cache_hits = 0
        self._cargo_writer = None
        self.recorder = recorder
        self.services = dict(get_snapshot=GetSnapshot, read_surface=ReadSurface, read_cells=ReadCells,
                             release_snapshot=ReleaseSnapshot)
        from uld_occ_observer.srv import ReadCargoGeometry
        self.services['read_cargo_geometry'] = ReadCargoGeometry
        if configuration.elevation_stats.enabled:
            from uld_occ_observer.srv import ReadElevationStatsV1
            self.services['read_elevation_stats_v1'] = ReadElevationStatsV1
        if configuration.measured_top:
            from uld_occ_observer.srv import ReadMeasuredTop
            self.services['read_measured_top'] = ReadMeasuredTop
        self.clients = {name:node.create_client(service,prefix.rstrip('/')+'/'+name)
                        for name,service in self.services.items()}
        self._pending_releases, self._release_lock = [], threading.Lock()
        self._wait_for_release = wait_for_release
        self._capture_fault = None
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
        from uld_occ_observer.msg import UpdateReceipt
        from luggage_mapping.receipt_window import ObservationReceiptWindow
        self._receipt_window = ObservationReceiptWindow()
        self._receipt_subscription = node.create_subscription(UpdateReceipt, self.prefix+'/receipts',
            self._receipt_window.add, QoSProfile(depth=1024, history=HistoryPolicy.KEEP_LAST,
                reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE))

    def wait_for_integration(self, source, minimum_stamp_ns, after_revision, timeout_s):
        return self._receipt_window.wait_for_integration(
            source, minimum_stamp_ns, after_revision, timeout_s)

    def qualified_free_transitions(self, baseline_snapshot, final_snapshot, settled_stamp_ns):
        """Temporal proof only; missing receipts do not invalidate map captures."""
        return self._receipt_window.qualified_free_transitions(
            baseline_snapshot, final_snapshot, settled_stamp_ns)

    def _release(self, lease):
        if lease.handle:
            with self._release_lock:
                self._pending_releases = [f for f in self._pending_releases if not self._released(f)]
                request = self.services['release_snapshot'].Request(handle=lease.handle)
                # Evidence failure cannot prevent mandatory resource release.
                try:
                    if self.recorder:self.recorder('observer_release_request',request)
                except Exception as error:self._capture_fault = error
                try:future = self.clients['release_snapshot'].call_async(request)
                except Exception as error:
                    self._capture_fault = error
                    raise
                # rclpy may queue the recorder after the wire future is done.
                # Publish completion only after both acknowledgement and recording.
                recorded = Future()
                self._pending_releases.append(recorded)

                def record_result(completed):
                    try:
                        response = completed.result()
                    except Exception as error:
                        recorded.set_exception(error)
                        return
                    try:
                        if self.recorder:
                            self.recorder('observer_release_response', response)
                    except Exception as error:
                        self._capture_fault = error
                    recorded.set_result(response)

                future.add_done_callback(record_result)

    @staticmethod
    def _released(future):
        return (future.done() and not future.cancelled() and future.exception() is None
                and release_acknowledged(future.result()))

    def _get(self, request, deadline):
        return self.call(self.clients['get_snapshot'], request, deadline, 'observer_get_snapshot',
                         late_response=self._release)

    def _await_releases(self, deadline):
        # Release is asynchronous. A following content refresh must wait for its
        # acknowledgement rather than mistaking an ordinary in-flight RPC for
        # a permanent backend fault. No new lease is allocated while uncertain.
        with self._release_lock:
            pending = tuple(self._pending_releases)
        for future in pending:
            if not future.done():
                wait = getattr(self, '_wait_for_release', None)
                if wait is not None:
                    # Only callers owning their executor may spin it here.
                    wait(future, timeout_sec=max(0., deadline-time.monotonic()))
                else:
                    completed = threading.Event()
                    future.add_done_callback(lambda _future, event=completed: event.set())
                    completed.wait(max(0., deadline-time.monotonic()))
            if not self._released(future):
                raise RuntimeError('OBSERVER_RELEASE_BACKEND_BUSY')
        if self._capture_fault is not None:
            raise RuntimeError('OBSERVER_RELEASE_CAPTURE_FAILED') from self._capture_fault

    def _lease_identity(self, lease, expected_epoch, expected_revision=None):
        """Validate owner/lease identity independently of its acquisition age."""
        identity = identity_record(lease.identity)
        admit_response(lease, identity, lease.validity.generation)
        if (not lease.handle or identity['epoch'] != expected_epoch
                or (expected_revision is not None and identity['map_revision'] != expected_revision)
                or not matches_configuration(lease.identity, self.config)):
            raise ValueError('OBSERVER_LEASE_CONFIGURATION_OR_FRESHNESS_MISMATCH')
        return identity

    def _admit_lease(self, lease, expected_epoch, expected_revision=None):
        # Refusals have no lease identity. Preserve the previous ValueError text.
        if lease.status == 'STALE':
            raise ObservationSnapshotStale('OBSERVER_RESPONSE_IDENTITY_OR_VALIDITY_MISMATCH')
        if lease.status == 'SNAPSHOT_PRESSURE':
            raise ObservationSnapshotPressure('OBSERVER_RESPONSE_IDENTITY_OR_VALIDITY_MISMATCH')
        identity = self._lease_identity(lease, expected_epoch, expected_revision)
        if not lease_age_admitted(lease, self.max_age_ms,
                                  static_environment=self.static_environment):
            raise ValueError('OBSERVER_LEASE_CONFIGURATION_OR_FRESHNESS_MISMATCH')
        return identity

    def capture_diagnostics(self, *, expected_epoch, deadline):
        """Archive frozen raw pages, including stale data, without a planning snapshot.

        The call recorder owns the raw request/response bytes. Return only an
        evidence receipt: this path cannot supply a MapSnapshot to a planner.
        Invalid epochs, owner identities and incomplete pages still fail.
        """
        epoch = normalize_epoch(expected_epoch, BACKEND_OBSERVER_O)
        if not epoch or epoch == '0':
            raise ValueError('OBSERVER_EXPECTED_EPOCH_REQUIRED')
        self._await_releases(deadline)
        request = self.services['get_snapshot'].Request(expected_epoch=int(epoch),
            exact_revision=False, max_age_ms=self.max_age_ms, allow_stale=True)
        lease = self._get(request, deadline)
        try:
            identity = self._lease_identity(lease, int(epoch))
            generation = lease.validity.generation
            nx, ny, nz = self.config.dimensions_xyz
            columns = self._pages('read_surface', lease.handle, nx*ny,
                                  identity, generation, deadline)
            evidence = bytearray()
            states = self._pages('read_cells', lease.handle, nx*ny*nz,
                identity, generation, deadline, evidence=evidence)
            validate_surface_columns(self.config, columns, states, evidence)
            receipt = dict(purpose='diagnostic_only', identity=identity,
                validity_generation=generation, stale=lease.stale, age_ns=lease.age_ns,
                surface_columns=len(columns), volume_cells=len(states))
            if self.config.elevation_stats.enabled:
                layer = self._pages('read_elevation_stats_v1', lease.handle, nx*ny,
                                    identity, generation, deadline)
                d = self.config.descriptor()
                data = elevation_columns(layer, nx*ny, d['floor_z'], d['ceiling_z'])
                if hashlib.sha256(data).hexdigest() != layer['evidence_digest']:
                    raise ValueError('CROSS_LAYER_REVISION_MISMATCH')
                receipt['elevation_evidence_digest'] = layer['evidence_digest']
            return receipt
        finally:
            self._release(lease)

    @contextmanager
    def pin_reference(self, *, scene_revision, request_id, expected_epoch, deadline):
        """Pin native metadata until the preparation owner acquires its map."""
        from luggage_mapping.reference import MapReference
        epoch = normalize_epoch(expected_epoch, BACKEND_OBSERVER_O)
        if not epoch or epoch == '0':
            raise ValueError('OBSERVER_EXPECTED_EPOCH_REQUIRED')
        self._await_releases(deadline)
        request = self.services['get_snapshot'].Request(expected_epoch=int(epoch),
            exact_revision=False, max_age_ms=self.max_age_ms, allow_stale=self.static_environment)
        lease = self._get(request, deadline)
        try:
            identity = self._admit_lease(lease, int(epoch))
            yield MapReference('observer', epoch, identity['map_revision'], identity['geometry_hash'])
        finally:
            self._release(lease)

    def check_source_lifecycle(self, *, scene_revision, expected_epoch, deadline, require_fresh=False):
        """Verify observer epoch, validity, config and freshness without reading voxel pages."""
        epoch = normalize_epoch(expected_epoch, BACKEND_OBSERVER_O)
        if not epoch or epoch == '0':
            raise ValueError('OBSERVER_EXPECTED_EPOCH_REQUIRED')
        if self._capture_fault is not None:
            raise RuntimeError('OBSERVER_RELEASE_CAPTURE_FAILED') from self._capture_fault
        self._await_releases(deadline)
        request = self.services['get_snapshot'].Request(expected_epoch=int(epoch),
            exact_revision=False, max_age_ms=self.max_age_ms,
            allow_stale=self.static_environment and not require_fresh)
        lease = self._get(request, deadline)
        try:
            identity = self._admit_lease(lease, int(epoch))
            if require_fresh and not lease_age_admitted(lease, self.max_age_ms, static_environment=False):
                raise ValueError('OBSERVER_LIFECYCLE_AGE_REFUSED')
            return OperationMapSource(scene_revision=scene_revision,
                content_sha256='0' * 64,
                **dict(identity, validity_generation=lease.validity.generation))
        finally:
            self._release(lease)

    def capture(self, *, scene_revision, request_id, expected_epoch, expected_revision, deadline,
                require_latest=True, retry_lost_handle=True, retry=None):
        """Restart a lost lease once unless the caller owns the second read."""
        epoch = normalize_epoch(expected_epoch, BACKEND_OBSERVER_O)
        if not epoch or epoch == '0':
            raise ValueError('OBSERVER_EXPECTED_EPOCH_REQUIRED')
        # The operation contract is string-based; O's native transport is uint64.
        expected_epoch = int(epoch)
        if self._capture_fault is not None:
            raise RuntimeError('OBSERVER_RELEASE_CAPTURE_FAILED') from self._capture_fault
        self._await_releases(deadline)
        if retry is None:
            retry = CaptureRetry()
        exact = expected_revision is not None
        request = self.services['get_snapshot'].Request(expected_epoch=expected_epoch,
            exact_revision=exact, expected_revision=expected_revision if exact else 0,
            max_age_ms=self.max_age_ms, allow_stale=self.static_environment)
        for attempt in range(1 if retry.discarded else 0, 2):
            lease = self._get(request, deadline)
            try:
                snapshot = self._capture_lease(lease, retry, scene_revision=scene_revision,
                    request_id=request_id, expected_epoch=expected_epoch, expected_revision=expected_revision,
                    deadline=deadline, require_latest=require_latest)
            except ObservationPageHandleLost:
                if not can_retry_handle_loss(
                        attempt=attempt, expected_revision=expected_revision, deadline=deadline):
                    raise
                retry.discarded = LeaseIdentity.from_response(lease)
                if not retry_lost_handle:
                    raise
                self._await_releases(deadline)
                if time.monotonic() >= deadline:
                    raise
                continue
            self._await_releases(deadline)
            if time.monotonic() >= deadline:
                raise TimeoutError('OBSERVER_RELEASE_DEADLINE')
            return replace(snapshot, lease_attempts=2) if attempt else snapshot

    def _capture_lease(self, lease, retry, *, scene_revision, request_id, expected_epoch,
                       expected_revision, deadline, require_latest):
        try:
            retry.check_replacement(lease)
            handle = lease.handle
            identity = self._admit_lease(lease, expected_epoch, expected_revision)
            self._receipt_window.bind_epoch(identity['epoch'])
            generation = lease.validity.generation
            nx, ny, nz = self.config.dimensions_xyz
            response = self.call(self.clients['read_cargo_geometry'],
                self.services['read_cargo_geometry'].Request(handle=handle), deadline, 'read_cargo_geometry')
            if expired_handle(response, identity, generation):
                raise ObservationPageHandleLost(response.status)
            admit_response(response, identity, generation, cross_layer=self.config.elevation_stats.enabled)
            cargo = tuple(response.geometry_json)
            cargo_sensor_free = tuple(response.sensor_free_indices_under_cargo)
            if cargo and not self.canonical_geometry:
                raise ValueError('CANONICAL_CARGO_REQUIRES_CANONICAL_CONSUMER')
            # A fresh admitted lease and cargo response are mandatory even on
            # a hit. Observation age is never renewed by cached content. O's
            # map_revision versions cells, provenance and surface projection.
            content_identity = tuple(sorted((k, v) for k, v in identity.items()
                if k not in ('observed_revision', 'last_integrated_stamp_ns')))
            page_key = (content_identity, generation, cargo, cargo_sensor_free)
            cached = self._page_cache if self.content_reuse and retry.discarded is None else None
            if cached is not None and cached[0] == page_key:
                _, frozen_columns, states, evidence = cached
                columns = [dict(row) for row in frozen_columns]
                self.page_cache_hits += 1
            else:
                columns = self._pages('read_surface',handle,nx*ny,identity,generation,deadline)
                evidence = bytearray()
                states = self._pages('read_cells',handle,nx*ny*nz,identity,generation,deadline,
                    region=CellRegion((0,0,0),(nx,ny,nz)), evidence=evidence)
                evidence = bytes(evidence)
            # Log odds can saturate while the measured endpoint still moves.
            if self.config.measured_top:
                tops = self._pages('read_measured_top',handle,nx*ny,identity,generation,deadline)
                for column in columns:
                    present, z = tops[column['y']*nx+column['x']]
                    column.update(has_measured_top=present, measured_top_z=z)
            elevation = None
            if self.config.elevation_stats.enabled:
                elevation = self._pages('read_elevation_stats_v1', handle, nx*ny,
                                        identity, generation, deadline)
            snapshot = assemble_snapshot(self.config,identity,generation,columns,states,
                scene_revision=scene_revision,request_id=request_id,evidence_sources=evidence,
                cargo_geometry_json=cargo, cargo_sensor_free_indices=cargo_sensor_free,
                elevation_stats_v1=elevation)
            if self.content_reuse:
                self._page_cache = (page_key, tuple(tuple(row.items()) for row in columns),
                                    bytes(states), bytes(evidence))
            if require_latest and not self.current(snapshot.source,deadline=deadline):
                raise ValueError('OBSERVER_SOURCE_CHANGED_DURING_CAPTURE')
            return snapshot
        finally:
            self._release(lease)

    def read_region(self, handle, identity, generation, region, *, deadline):
        """Read explicit coverage inside an already admitted, still-owned lease.

        This low-level operation never acquires/releases/rebinds a snapshot. The
        capture owner must validate freshness and release even after a failure.
        """
        descriptor = self.config.descriptor()
        grid = NativeGrid(self.config.resolution_m,
                          (-descriptor['length']/2, -descriptor['width']/2, descriptor['floor_z']),
                          self.config.dimensions_xyz)
        region.validate_grid(grid)
        raw = self._pages('read_cells', handle, region.count, identity, generation,
                          deadline, region=region)
        provenance = freeze(dict(producer='observer', identity=identity,
                                 validity_generation=generation))
        return CellBlock(grid, region, provenance, bytes(0 if s == 3 else s for s in raw),
                         bytes(s != 3 for s in raw))

    def _pages(self, name, handle, count, identity, generation, deadline, *, region=None, evidence=None):
        def fetch(**args):
            return self.call(self.clients[name], self.services[name].Request(**args), deadline, 'observer_'+name)

        return self.read_pages(self.config, name, handle, count, identity, generation, fetch,
                               region=region, evidence=evidence)

    @staticmethod
    def read_pages(config, name, handle, count, identity, generation, fetch, *, region=None, evidence=None):
        """Apply the same page sequence and payload checks to live and recorded reads."""
        if name == 'read_cells':
            region = region or CellRegion((0, 0, 0), config.dimensions_xyz)
            if (region.count != count or any(b > n for b, n in
                    zip(region.end, config.dimensions_xyz))):
                raise ValueError('OBSERVER_REGION_COUNT_OR_BOUNDS')
        elif region is not None:
            raise ValueError('OBSERVER_SURFACE_IS_FULL_DOMAIN')
        values, cursor = (bytearray() if name == 'read_cells' else []), 0
        elevation = None
        for _ in range(math.ceil(count/OBSERVER_PAGE_CELLS)):
            args = dict(handle=handle,cursor=cursor,limit=OBSERVER_PAGE_CELLS)
            if name == 'read_cells':
                args.update(begin=list(region.begin),end=list(region.end))
            page = fetch(**args)
            if expired_handle(page, identity, generation):
                raise ObservationPageHandleLost(page.status)
            admit_response(page, identity, generation, cross_layer=config.elevation_stats.enabled)
            if name == 'read_cells':
                chunk = page.states
                if not cell_page_shape_matches(page):
                    raise ValueError('OBSERVER_RESPONSE_IDENTITY_OR_VALIDITY_MISMATCH')
                if any(v not in (0, 1, 2, 3) for v in chunk):
                    raise ValueError('OBSERVER_INVALID_CELL_STATE')
                if evidence is not None:
                    evidence.extend(page.evidence_sources)
            elif name == 'read_elevation_stats_v1':
                if elevation is None:
                    d = config.descriptor()
                    elevation = dict(identity=identity_record(page.identity),
                        validity_generation=page.validity.generation,
                        evidence_digest=page.evidence_digest, frame_id='container_link',
                        dimensions_xyz=list(config.dimensions_xyz),
                        origin_container=[-d['length']/2, -d['width']/2, d['floor_z']],
                        resolution_m=config.resolution_m,
                        **{key: [] for key in ELEVATION_FIELDS})
                if page.evidence_digest != elevation['evidence_digest']:
                    raise ValueError('CROSS_LAYER_REVISION_MISMATCH')
                if len({len(getattr(page, key)) for key in ELEVATION_FIELDS}) != 1:
                    raise ValueError('ELEVATION_GRID_MISMATCH')
                chunk = page.valid
            elif name == 'read_measured_top':
                if len(page.has_measured_top) != len(page.measured_top_z):
                    raise ValueError('OBSERVER_MEASURED_PAGE_SHAPE')
                chunk = list(zip(page.has_measured_top, page.measured_top_z))
            else:
                chunk = surface_page_columns(page)
            if (not len(chunk) or len(chunk) > OBSERVER_PAGE_CELLS
                    or page.next_cursor != cursor+len(chunk) or cursor+len(chunk) > count
                    or page.done != (cursor+len(chunk) == count)):
                raise ValueError('OBSERVER_PAGE_PROGRESS_OR_COMPLETENESS')
            # Owner pages fill limit except for the final tail. Accepting a short
            # intermediate page would invalidate the dimension-derived page bound.
            if not page.done and len(chunk) != OBSERVER_PAGE_CELLS:
                raise ValueError('OBSERVER_SHORT_INTERMEDIATE_PAGE')
            if elevation is None:
                values.extend(chunk)
            else:
                for key in ELEVATION_FIELDS:
                    elevation[key].extend(getattr(page, key))
            if page.done:
                if elevation is not None:
                    return elevation
                return bytes(values) if name == 'read_cells' else values
            cursor = page.next_cursor
        raise ValueError('OBSERVER_PAGE_LIMIT')

    def apply_cargo_geometry(self, source, geometry, *, event_id, expected_previous_digest, deadline, shrink_proof=None):
        """CAS through O's sole writer; a failed update cannot authorize planning."""
        if not self.canonical_geometry or source.producer != 'observer':
            raise ValueError('CANONICAL_OBSERVER_SOURCE_REQUIRED')
        from luggage_description.payload_geometry.phase_geometry import PlacedGeometry
        from uld_occ_observer.srv import ApplyCargoStateV2
        if type(geometry) is not PlacedGeometry or geometry.frame_id != 'container_link':
            raise ValueError('CONTAINER_CARGO_AUTHORITY_REQUIRED')
        if self._cargo_writer is None:
            self._cargo_writer = self.node.create_client(ApplyCargoStateV2, self.prefix+'/apply_cargo_state_v2')
        request = ApplyCargoStateV2.Request(expected_epoch=int(source.epoch),
            geometry_hash=source.geometry_hash, config_digest=source.config_digest,
            event_id=event_id, expected_previous_state_digest=expected_previous_digest,
            expected_map_revision=source.map_revision if geometry.geometry.phase == 'settled' else 0,
            update_json=json.dumps(geometry.update_record(event_id.split(':',1)[0]), sort_keys=True, separators=(',', ':'), allow_nan=False),
            shrink_proof_json=json.dumps(shrink_proof,sort_keys=True,separators=(',', ':'),allow_nan=False) if shrink_proof else '')
        result = self.call(self._cargo_writer, request, deadline, 'apply_cargo_geometry')
        if result.status != 'OK':
            raise RuntimeError('APPLY_CARGO_GEOMETRY:'+result.status)
        return result

    def invalidate_verified_empty(self, source, *, begin_container, end_container, reason, deadline):
        """Withdraw prior authority after a physical disturbance; never write hits."""
        if type(source) is not OperationMapSource or source.producer != 'observer':
            raise ValueError('BOUND_OBSERVER_SOURCE_REQUIRED')
        from uld_occ_observer.srv import InvalidateVerifiedEmpty
        if self._invalidate_verification_client is None:
            self._invalidate_verification_client = self.node.create_client(
                InvalidateVerifiedEmpty, self.prefix+'/invalidate_verified_empty')
        request = InvalidateVerifiedEmpty.Request(expected_epoch=int(source.epoch),
            geometry_hash=source.geometry_hash, config_digest=source.config_digest,
            reason=reason, has_region=begin_container is not None,
            begin_container=list(begin_container) if begin_container is not None else [0.]*3,
            end_container=list(end_container) if end_container is not None else [0.]*3)
        result = self.call(self._invalidate_verification_client, request, deadline, 'invalidate_verified_empty')
        if result.status != 'OK':
            raise RuntimeError('INVALIDATE_VERIFIED_EMPTY:'+result.status)
        return result

    def current(self, source, *, deadline):
        # GetValidity reports the transition-time version, not the latest map.
        # A fresh lease also checks observation age in the owner's clock.
        if self._capture_fault is not None or source.producer != 'observer':return False
        request = self.services['get_snapshot'].Request(expected_epoch=int(source.epoch),
            exact_revision=False, max_age_ms=self.max_age_ms, allow_stale=self.static_environment)
        lease = self._get(request,deadline)
        try:
            return (lease.status == 'OK' and bool(lease.handle)
                and lease_age_admitted(lease, self.max_age_ms,
                    static_environment=self.static_environment)
                and lease.validity.state == 'VALID' and str(lease.validity.epoch) == source.epoch
                and lease.validity.generation == source.validity_generation
                and all((str(identity_record(lease.identity)[name]) if name == 'epoch'
                         else identity_record(lease.identity)[name]) == getattr(source,name)
                        for name in CONTENT_VERSION_FIELDS)
                and lease.identity.observed_revision >= source.observed_revision
                and lease.identity.last_integrated_stamp_ns >= source.last_integrated_stamp_ns)
        finally:
            self._release(lease)

    def planning_current(self, checked, *, deadline):
        """Metadata-only lifecycle gate; native execution checks own geometry.

        Routine sensor changes may advance any voxel or support height. They
        do not revoke a certified plan inside the same fresh, VALID authority.
        No ReadCells/ReadSurface is performed and retained evidence is untouched.
        """
        from luggage_mapping.source import source_lifecycle_progress
        source = checked.source
        if source.producer != 'observer':
            return False
        try:
            current = self.check_source_lifecycle(scene_revision=source.scene_revision,
                expected_epoch=source.epoch, deadline=deadline, require_fresh=True)
        except ValueError:
            return False
        return source_lifecycle_progress(source, current)
