"""Translate resolved arm settings into native, Prepare and Execute parameters."""
import math
from pathlib import Path

from luggage_description.operation_ratios import OperationRatios
from luggage_planning.joint_operation.connection_configuration import ConnectionConfiguration


def _boolean(value):
    if type(value) is bool:
        return value
    if value in ('true', 'false'):
        return value == 'true'
    raise ValueError('BOOLEAN_CONNECTION_OPTION_REQUIRED')


def connection_selection(config):
    seed = config.get('operation_connection_random_seed', 0)
    if type(seed) is not int and not (isinstance(seed, str) and seed.isascii() and seed.isdecimal()):
        raise ValueError('INTEGER_CONNECTION_SEED_REQUIRED')
    return ConnectionConfiguration(
        backend=str(config.get('operation_connection_backend', 'legacy')),
        interface=str(config.get('operation_connection_interface', 'v2')),
        random_seed=int(seed),
        direct_check=_boolean(config.get('operation_connection_direct_check', True)),
        reuse_graph=_boolean(config.get('operation_connection_reuse_graph', False)),
        routing=str(config.get('operation_connection_routing', 'ordered')))


def operation_search_parameters(config):
    """Validate mode/subset at launch, before composing nodes."""
    from luggage_planning.joint_operation.search_configuration import SearchConfiguration
    orientations = config.get('operation_search_allowed_orientations', 'wdh,dwh')
    if isinstance(orientations, str):
        orientations = [value.strip() for value in orientations.split(',')]
    selection = SearchConfiguration(
        str(config.get('operation_search_mode', 'legacy')), tuple(orientations),
        int(config.get('operation_search_session_max_bytes', 1024**3)),
        pipeline_mode=str(config.get('operation_pipeline_mode', 'reference')),
        placement_policy=str(config.get('operation_placement_policy', 'legacy')))
    if config.get('operation_post_place_completion_policy', 'top_fresh') != 'top_fresh':
        raise ValueError('POST_PLACE_TOP_FRESH_REQUIRED')
    return dict(
        search_mode=selection.mode, pipeline_mode=selection.pipeline_mode,
        placement_policy=selection.placement_policy,
        search_allowed_orientations=[value.value for value in selection.allowed_orientation_ids],
        search_session_max_bytes=selection.session_max_bytes)


def operation_path_cache_directory(config):
    """Keep proposals in a separate directory per run when run_local is selected."""
    scope = str(config.get('operation_path_cache_scope', 'shared'))
    if scope == 'shared':
        return str(Path.home() / '.ros' / 'luggage_successful_paths')
    if scope == 'disabled':
        return ''
    if scope != 'run_local':
        raise ValueError('UNKNOWN_OPERATION_PATH_CACHE_SCOPE')
    folder = Path(config['operation_run_dir'])
    if not folder.is_absolute():
        raise ValueError('ABSOLUTE_RUN_LOCAL_PATH_CACHE_REQUIRED')
    return str(folder / 'successful_paths')


def operation_evidence_lifetime_s(config):
    """Retain the same acquisition for the composed, bounded operation window.

    This is storage lifetime, not physical freshness or timestamp renewal.
    Identity/model changes still revoke the owner's frozen evidence.
    """
    from luggage_planning.joint_operation.preparation_profile import execution_observation_age_limit_ns
    preparation = float(config['operation_prepare_budget_s'])
    execution = float(config.get('operation_execution_budget_s', 600.))
    if not math.isfinite(execution) or execution <= 0:
        raise ValueError('FINITE_OPERATION_EXECUTION_BUDGET_REQUIRED')
    return execution_observation_age_limit_ns(preparation) / 1e9 + execution


def prepare_parameters(config, connection_config):
    ratios = OperationRatios.from_config(config)
    return dict(
        min_support_ratio=ratios.min_support_ratio,
        operation_ratios_sha256=ratios.digest,
        trajectory_postprocess_backend=str(config.get('trajectory_postprocess_backend', 'off')),
        **operation_search_parameters(config),
        **connection_config.prepare_parameters,
        connection_guide_repair_enabled=_boolean(config.get('operation_connection_guide_repair_enabled', True)),
        connection_max_edge_s=float(config.get('operation_connection_max_edge_s', 2.)),
        placement_batch_size=int(config.get('operation_placement_batch_size', 4)),
        max_native_candidates=int(config.get('operation_max_native_candidates', 16)),
        max_branch_attempts=int(config.get('operation_max_branch_attempts', 3)),
        max_branch_attempts_per_candidate=int(config.get('operation_max_branch_attempts_per_candidate', 2)),
        max_contact_proposals_per_direction=int(config.get('operation_max_contact_proposals_per_direction', 2)),
        issued_plan_lifetime_s=operation_evidence_lifetime_s(config),
        max_preparation_budget_s=float(config['operation_prepare_budget_s']))


def motion_parameters(config, sources):
    ratios = OperationRatios.from_config(config)
    return dict(
        min_support_ratio=ratios.min_support_ratio,
        operation_o_sources=sources,
        operation_lidar_frame=config.get('operation_lidar_frame', 'livox_frame'),
        max_preparation_budget_s=float(config['operation_prepare_budget_s']),
        operation_max_budget_s=float(config.get('operation_execution_budget_s', 600.)),
        operation_source_refresh_attempts=int(config.get('operation_source_refresh_attempts', 2)),
        operation_post_place_views=int(config.get('operation_post_place_views', 0)),
        operation_post_place_completion_policy=str(config.get('operation_post_place_completion_policy', 'top_fresh')),
        observation_postprocess_backend=str(config.get('observation_postprocess_backend', 'off')),
        release_observation_min_ratio=ratios.post_place_min_coverage_ratio)
