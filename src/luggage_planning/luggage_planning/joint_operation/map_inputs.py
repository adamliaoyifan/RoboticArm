"""Select one read-only map port for complete-operation preparation and execution.

The owner supplies confirmation, native coverage and operation provenance in one
snapshot. Topics and separately acquired legacy volumes cannot substitute for it.
"""
from luggage_description.cargo_grid_parameters import resolve_resolution
from luggage_description.container_geometry import descriptor_from_scene_config
from luggage_mapping.grid_g import GridGSnapshotPort
from luggage_mapping.grid_g_snapshot import GridGConfiguration
from luggage_mapping.observer import DEFAULT_OBSERVER_MAX_AGE_MS, ObserverConfiguration, ObserverSnapshotPort


def operation_map_port(node, *, backend, scene_config, param, call, recorder, canonical_geometry=None, pipeline_mode=None):
    """Resolve startup configuration once; never select a fallback after failure."""
    from .pipeline_configuration import PipelineConfiguration
    pipeline = PipelineConfiguration(str(param('pipeline_mode', 'reference') if pipeline_mode is None else pipeline_mode))
    static_environment = param('map_static_environment', False)
    # Preparation resolves this flag together with its search mode. Execution
    # has no search policy and resolves the launch parameter at this boundary.
    if canonical_geometry is None:
        canonical_geometry = param('canonical_phase_geometry', False)
    if backend == 'observer':
        configuration = ObserverConfiguration.load(param('observer_geometry_file',''),
            param('observer_config_file',''))
        return ObserverSnapshotPort(node, configuration=configuration, call=call,
            prefix=str(param('observer_prefix','/uld_occ_observer')),
            max_age_ms=int(param('observer_max_age_ms', DEFAULT_OBSERVER_MAX_AGE_MS)), recorder=recorder,
            static_environment=static_environment, canonical_geometry=canonical_geometry, content_reuse=pipeline.reuse)
    if backend == 'grid_g':
        if canonical_geometry:
            raise ValueError('CANONICAL_GEOMETRY_REQUIRES_OBSERVER_OWNER')
        resolution = resolve_resolution(param('cargo_map_resolution_m',''))
        configuration = GridGConfiguration.from_descriptor(
            descriptor_from_scene_config(scene_config).descriptor(), resolution)
        return GridGSnapshotPort(node, configuration=configuration, call=call,
            prefix=str(param('grid_g_prefix','/cargo_map')),
            max_age_ms=int(param('grid_g_max_age_ms',1000)), recorder=recorder,
            static_environment=static_environment)
    raise ValueError('map_backend must be observer or grid_g')


def operation_consumer_parameters(*, search_mode, map_owner):
    """Bind every auxiliary reader to the same frozen operation policy.

    This declares cargo-contract support, not write permission or certification.
    The observer and scene composer still validate snapshot and cargo identity.
    """
    from .search_configuration import SearchConfiguration
    selection = SearchConfiguration(search_mode)
    return dict(observer_geometry_file=map_owner['geometry_file'],
                observer_config_file=map_owner['config_file'],
                cargo_map_resolution_m=str(map_owner['resolution_m']),
                canonical_phase_geometry=selection.mode == 'canonical')
