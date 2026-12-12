"""Resolve the ranker and model as one launch choice, shared by simulation and hardware."""

from luggage_description.runtime_profile import PROFILE_SENTINEL, load_profile
from luggage_planning.joint_operation.ranker_selection import validate_selection


def ranker_overrides(position_ranker, policy_weights):
    """Clear only inherited weights on an explicit switch back to native."""
    overrides = {}
    if position_ranker not in (None, PROFILE_SENTINEL):
        overrides['operation_position_ranker'] = position_ranker
    if policy_weights not in (None, PROFILE_SENTINEL):
        overrides['operation_policy_weights'] = policy_weights
    elif position_ranker == 'native':
        overrides['operation_policy_weights'] = ''
    return overrides


def launch_ranker(config):
    """Check the local release before composing any services."""
    mode = config.get('operation_position_ranker', 'native')
    weights = config.get('operation_policy_weights', '')
    search = config.get('operation_search_mode', 'legacy')
    geometry_hash = None
    if mode in ('learned', 'hybrid'):
        from luggage_description.container_geometry import descriptor_from_scene_config
        from luggage_description.scene_tf_config_utils import load_scene_tf_config

        scene = load_scene_tf_config(config['scene_tf_config'])
        geometry_hash = descriptor_from_scene_config(scene).geometry_hash
    try:
        if not isinstance(mode, str) or not isinstance(weights, str):
            raise ValueError('RANKER_AND_WEIGHTS_MUST_BE_STRINGS')
        return validate_selection(mode, weights, search, geometry_hash)
    except ValueError as error:
        raise ValueError(
            f'{error} (position_ranker={mode!r}, policy_weights={weights!r}, search_mode={search!r})'
        ) from error


def simulation_ranker(profile, position_ranker, policy_weights):
    """Resolve a frozen profile before ROS discovery, using the simulation scene default."""
    from pathlib import Path
    from ament_index_python.packages import get_package_share_directory

    if policy_weights == PROFILE_SENTINEL:
        raise ValueError('ABSOLUTE_MODEL_SAFETENSORS_REQUIRED')
    config = load_profile(profile)
    config.update(ranker_overrides(position_ranker, policy_weights))
    if 'scene_tf_config' not in config and config.get('operation_position_ranker') in ('learned', 'hybrid'):
        config['scene_tf_config'] = str(Path(get_package_share_directory('luggage_description')) /
                                        'config/scene_tf_deploy_update.yaml')
    return launch_ranker(config)


def ranker_binding(selection):
    """Prepare rechecks both digests at load time. Native keeps the previous parameter set."""
    if selection.position_ranker == 'native':
        return {}
    return dict(position_ranker=selection.position_ranker, policy_weights=selection.policy_weights,
                policy_weights_sha256=selection.weights_sha256,
                policy_manifest_sha256=selection.manifest_sha256)
