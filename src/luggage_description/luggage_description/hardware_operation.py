"""Shared arm settings for hardware packing, Orin mapping and pickup perception."""
from pathlib import Path

from .operation_defaults import (
    ARM_OPERATION_PROFILE, FrozenOperation, NATIVE_SUPPORT, operation_support,
    resolve_operation_settings, support_thresholds_from_json,
)
from .runtime_profile import PROFILE_SENTINEL, load_profile


# Prepare and Execute reject these three capabilities on a real clock.
HARDWARE_CLOCK_RESTRICTIONS = dict(operation_cpp_decision='false',
    operation_support_policy=NATIVE_SUPPORT, operation_vertical_policy_file='')


def resolve_hardware_arm(share, site, overrides):
    """Project the same site profile onto the arm keys on either host."""
    arm = load_profile(ARM_OPERATION_PROFILE)
    if arm['planning_pipeline'] != 'joint_operation':
        raise ValueError('hardware packing requires joint_operation')
    keys = arm.keys() | {'operation_run_dir', 'operation_settled_geometry_calibration_file',
                         'operation_position_ranker', 'operation_policy_weights'}
    # The packing entry pins the route. Preserve the checked base as its source.
    configurable = keys - {'planning_pipeline'}
    inherited = set(arm)
    for key in configurable & site.keys():
        # Colcon can copy the shared YAML. Compare the whole declaring layer,
        # so even an equal value redeclared by a site remains an explicit choice.
        if key in arm and site.source_digests[key] == arm.source_digests[key]:
            continue
        inherited.discard(key)
        arm[key] = site[key]
        arm.sources[key] = site.sources[key]
    cli = {key: overrides[key] for key in configurable & overrides.keys()
           if overrides[key] != PROFILE_SENTINEL}
    inherited.difference_update(cli)
    config = resolve_operation_settings(share, arm, cli)
    # Validate the requested policy name, but check dependencies on the
    # effective policy. Native support permits disabling C++ or elevation.
    support_thresholds_from_json(config['operation_support_policy'], config['operation_support_thresholds_json'])
    operation_support({**config, **HARDWARE_CLOCK_RESTRICTIONS})
    values = {key: config[key] for key in keys}
    sources = {key: config.sources[key] for key in keys}

    # Canonical search is still opt-in on hardware, including when a site
    # explicitly extends the installed shared profile.
    mode = 'operation_search_mode'
    policy = 'operation_settled_geometry_policy_file'
    if mode in inherited:
        values[mode] = 'legacy'
        sources[mode] = 'hardware_default'
    if (policy in inherited and values[policy] == 'builtin_1cm'
            and (values[mode] != 'canonical' or values['operation_settled_geometry_calibration_file'])):
        values[policy] = ''
        sources[policy] = 'hardware_default'
    return FrozenOperation(values, sources)


def add_hardware_map_arguments(parser):
    """Select the same scene and grid in both read-only Orin viewers."""
    parser.add_argument('--scene', type=Path)
    parser.add_argument('--profile-config', type=Path, help='Site profile used by orin_mapping')
    parser.add_argument('--observer', type=Path, help='Effective observer.yaml from the map owner')
    parser.add_argument('--cargo-map-resolution-m', type=float)


def hardware_map_inputs(args):
    """Read the hardware map inputs without creating owner artifacts.

    An explicit observer path points to the effective, staged owner file.
    """
    import yaml
    from ament_index_python.packages import get_package_share_directory

    from .cargo_grid_parameters import resolve_resolution
    from .deploy_manifest import SITE_SCENE

    share = Path(get_package_share_directory('luggage_description'))
    site = load_profile(args.profile_config)
    scene = Path(args.scene or site.get('scene_tf_config') or share / SITE_SCENE)
    resolution = args.cargo_map_resolution_m
    if resolution is None:
        if args.observer is not None:
            resolution = yaml.safe_load(args.observer.read_bytes())['resolution_m']
        else:
            resolution = resolve_hardware_arm(share, site, {})['cargo_map_resolution_m']
    return scene, resolve_resolution(resolution)
