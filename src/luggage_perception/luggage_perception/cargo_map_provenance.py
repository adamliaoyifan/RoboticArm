"""Effective G configuration and source binding; no sensor or fusion mutation."""
import hashlib

from luggage_mapping.source import OperationMapSource
from luggage_mapping.surface import freeze
from luggage_perception.cargo_map_query import QueryError


def effective_configuration(mapper, *, require_confirmation, validity_max_age_ns,
                            input_configuration, require_initial_declaration=False):
    """Canonical bytes from effective values, including expanded fusion defaults.

    The node supplies its actual input policy. A declared but unused YAML path
    does not describe the running mapper and must not be used as provenance.
    """
    occupancy = mapper._occupancy
    fusion = {name: getattr(occupancy, name) for name in (
        'enabled', 'hit_increment', 'miss_increment', 'minimum', 'maximum',
        'occupied_threshold', 'free_threshold')}
    return freeze(dict(schema='grid_g_effective_configuration_v1',
        initialization_policy='explicit_active_hull_separate_evidence',
        require_initial_declaration=bool(require_initial_declaration),
        geometry_descriptor=mapper.geometry_descriptor,
        resolution_m=mapper.resolution, dimensions_xyz=(mapper.nx, mapper.ny, mapper.nz),
        inner_size=(mapper.inner_l, mapper.inner_w, mapper.inner_h),
        center_container=mapper.center, yaw_container_rad=mapper.yaw,
        active_sha256=hashlib.sha256(bytes(mapper._active)).hexdigest(),
        fusion=fusion, max_raycast_points=mapper.max_raycast_points,
        require_confirmation=bool(require_confirmation),
        validity_max_age_ns=int(validity_max_age_ns), clock_domain='ros',
        input_configuration=dict(input_configuration or {})))


def source_for_snapshot(data, lifecycle, *, scene_revision, confirmation_required):
    """Bind one currently selected query and its simultaneous lifecycle record.

    Store must hold its transaction lock and verify the full query is current.
    Acquisition comes from this immutable query, never a later status timestamp.
    """
    snapshot = data.map_snapshot
    declaration_only = (snapshot.map_source == 'initial_empty'
        and bool(snapshot.initialization_id) and bool(snapshot.declared_by)
        and snapshot.initialization_stamp_ns > 0
        and snapshot.acquisition_stamp_ns == 0 and lifecycle.observed_revision == 0)
    measured = snapshot.map_source == 'measured' and snapshot.acquisition_stamp_ns > 0
    if (lifecycle.state != 'VALID' or not (declaration_only or measured)
            or not snapshot.occupancy_confirmed or snapshot.pending_changes
            or (snapshot.placed_count > 0 and not confirmation_required)):
        raise QueryError('MAP_OPERATION_SOURCE_NOT_ADMITTED')
    if (lifecycle.backend != 'grid_g' or lifecycle.epoch != data.identity.epoch
            or lifecycle.geometry_hash != data.grid.geometry_hash
            or lifecycle.last_integrated_stamp_ns != snapshot.acquisition_stamp_ns):
        raise QueryError('MAP_OPERATION_SOURCE_PROVENANCE_MISMATCH')
    return OperationMapSource(producer='grid_g', scene_revision=scene_revision,
        geometry_hash=data.grid.geometry_hash, epoch=data.identity.epoch,
        map_revision=data.identity.revision, observed_revision=lifecycle.observed_revision,
        last_integrated_stamp_ns=snapshot.acquisition_stamp_ns,
        config_digest=lifecycle.config_digest, clock_domain=lifecycle.clock_domain,
        validity_generation=lifecycle.generation, content_sha256=data.identity.voxel_digest,
        initialization_id=snapshot.initialization_id, declared_by=snapshot.declared_by,
        initialization_stamp_ns=snapshot.initialization_stamp_ns)
