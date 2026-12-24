"""Complete native-grid evidence shared by O and G readers.

A snapshot is read-only evidence, never motion permission. Partial cell blocks
remain in regions.py and cannot masquerade as a complete volume here.
"""
from dataclasses import asdict, dataclass, field
import json
from typing import Protocol

from luggage_mapping.source import OperationMapSource
from luggage_mapping.surface import ConfirmedSurface, require_elevation_binding


@dataclass(frozen=True)
class MapVolume:
    source: OperationMapSource
    resolution_m: float
    origin_container: tuple
    dimensions_xyz: tuple
    states: bytes
    active: tuple
    evidence_sources: bytes = b''
    cargo_geometry_json: tuple = ()
    cargo_sensor_free_indices: tuple = ()
    elevation_evidence_digest: str = ''


@dataclass(frozen=True)
class MapSnapshot:
    source: OperationMapSource
    surface: ConfirmedSurface
    volume: MapVolume
    # Transport cost belongs to the reader's budget, outside map identity.
    lease_attempts: int = field(default=1, compare=False)


class SnapshotPort(Protocol):
    """One deadline per capture; adapters own all token/lease cleanup."""
    def capture(self, *, scene_revision, request_id, expected_epoch,
                expected_revision, deadline, require_latest=True) -> MapSnapshot: ...

    def current(self, source: OperationMapSource, *, deadline) -> bool: ...

    def planning_current(self, checked: MapSnapshot, *, deadline) -> bool: ...


def require_surface_volume_binding(surface: ConfirmedSurface, volume: MapVolume):
    """Admit source coherence without exposing O/G wire details downstream.

    O's content digest is its planning-content hash. G's full query digest also
    covers fusion bookkeeping; its voxel digest binds planning volume. Both
    must agree with captured confirmation, never a later owner state.
    """
    record = surface.record()
    confirmation = json.loads(surface.confirmation_json)
    source = volume.source
    if (volume.elevation_evidence_digest or 'elevation_stats_v1' in confirmation
            or 'elevation_evidence_digest' in confirmation or 'elevation_config' in confirmation):
        require_elevation_binding(record, confirmation, volume)
    matched = ((source.scene_revision, source.geometry_hash, source.map_revision) ==
        (record['scene_revision'], record['geometry_hash'], record['map_revision']))
    if source.producer == 'observer':
        matched = (matched and confirmation.get('source') == 'observer'
            and confirmation.get('observer_source') == asdict(source)
            and record.get('content_digest') == source.content_sha256)
    elif source.producer == 'grid_g':
        identity = confirmation.get('query_identity', {})
        matched = (matched and confirmation.get('producer') == 'grid_g'
            and confirmation.get('source') == asdict(source)
            and record.get('epoch') == source.epoch
            and identity.get('epoch') == source.epoch
            and identity.get('revision') == source.map_revision
            and identity.get('voxel_digest') == source.content_sha256
            and identity.get('content_digest') == record.get('content_digest'))
    else:
        matched = False
    if not matched:
        raise ValueError('MAP_SURFACE_VOLUME_SOURCE_MISMATCH')


def same_native_collision_content(left, right):
    """Compare collision-relevant native data of two complete MapSnapshots.

    Compare volume geometry, states and active coverage, plus the surface
    bounds/grid, states and measured top heights listed below. Source identity,
    map/observation revisions, timestamps and fusion bookkeeping are excluded.

    Callers separately admit backend, epoch, configuration, validity generation
    and monotonic revisions/acquisition. Equal content does not prove freshness
    or execution permission and never refreshes the original evidence time.
    Use source.same_planning_source_identity when a source binding is required.
    """
    a, b = left.volume, right.volume
    if (a.resolution_m, a.origin_container, a.dimensions_xyz, a.states, a.active, a.evidence_sources, a.cargo_geometry_json) != (
            b.resolution_m, b.origin_container, b.dimensions_xyz, b.states, b.active, b.evidence_sources, b.cargo_geometry_json):
        return False
    a, b = left.surface.record(), right.surface.record()
    return all(a[key] == b[key] for key in (
        'floor_z_container', 'ceiling_z_container', 'resolution_m',
        'origin_xy_container', 'state', 'surface_z_container'))
