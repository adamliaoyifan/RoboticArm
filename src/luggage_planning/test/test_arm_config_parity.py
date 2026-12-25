"""Compare installed launch inputs and node parameters without starting devices."""
from contextlib import ExitStack
import hashlib
import json
from pathlib import Path
import runpy
from unittest.mock import patch

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchContext
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters, normalize_parameters
import pytest
import yaml

from luggage_description.operation_defaults import ARM_OPERATION_PROFILE, FrozenOperation
from luggage_description.runtime_profile import load_profile
from luggage_newton import control, inputs
from luggage_newton.operation import resolved_configuration
from luggage_planning.joint_operation.motion import ENDPOINT_JOINT_TOLERANCE_RAD
from luggage_sim_runtime import newton_operation_launch, operation_launch
from test_hardware_plan_only_launch import launch_module
from test_pe_p07_hardware_launch import expand

ROOT = Path(__file__).resolve().parents[3]
OBSERVED = ROOT / 'scripts/production/config/observed_cpp_vertical.yaml'


def test_controller_path_constraints_and_newton_binding(tmp_path, monkeypatch):
    expected = Path(get_package_share_directory('elfin_control')) / 'config/elfin_controllers.yaml'
    assert expected.read_bytes() == (ROOT / 'src/elfin_control/config/elfin_controllers.yaml').read_bytes()
    entry = Path(get_package_share_directory('elfin_mvp_bringup')) / 'launch/control.launch.py'
    paths = []
    original = Node.__init__

    def capture(node, **kwargs):
        original(node, **kwargs)
        if kwargs['executable'] == 'ros2_control_node':
            paths.append(Path(kwargs['parameters'][1].perform(LaunchContext())))

    with patch.object(Node, '__init__', capture):
        PythonLaunchDescriptionSource(str(entry)).get_launch_description(LaunchContext())
    assert paths == [expected]
    # Stop at process creation, after the manager wrote the actual params file.
    monkeypatch.setattr(control, 'description', lambda _: '<robot/>')
    with patch.object(Path, 'read_bytes', autospec=True, side_effect=Path.read_bytes) as read, \
            patch.object(control.subprocess, 'Popen', side_effect=RuntimeError('no process')):
        with pytest.raises(RuntimeError, match='no process'):
            with control.manager(None, tmp_path):
                pytest.fail('manager started')
    read.assert_any_call(expected)
    params = yaml.safe_load(expected.read_bytes())['elfin_arm_controller']['ros__parameters']
    sim = yaml.safe_load((tmp_path / 'controllers.yaml').read_bytes())
    assert sim['elfin_arm_controller']['ros__parameters'] == dict(params, use_sim_time=True)
    assert params['joints'] == [f'elfin_joint{i}' for i in range(1, 7)]
    constraints = params['constraints']
    assert constraints['goal_time'] == .5 and constraints['stopped_velocity_tolerance'] == .05
    for joint in params['joints']:
        assert constraints[joint] == {'trajectory': .1, 'goal': .008}
        assert 0 < constraints[joint]['goal'] < ENDPOINT_JOINT_TOLERANCE_RAD == .01

    prefix = Path(get_package_prefix('luggage_newton')).parent
    (tmp_path / 'install').symlink_to(prefix, target_is_directory=True)
    files = inputs.installed_control(tmp_path)
    configs = {name: digest for name, digest in files.items() if name.endswith('.yaml')}
    assert configs == {str(expected.relative_to(prefix)): inputs.digest(expected)}


def parameters(blocks):
    return {k: v for block in evaluate_parameters(LaunchContext(), normalize_parameters(blocks))
            for k, v in block.items()}


@pytest.mark.parametrize('canonical', [False, True])
def test_shared_profile_and_composed_nodes(tmp_path, monkeypatch, canonical):
    installed = Path(get_package_share_directory('luggage_description')) / 'config/arm_operation_shared.yaml'
    assert installed.read_bytes() == (ROOT / 'src/luggage_description/config' / installed.name).read_bytes()
    shared = load_profile(installed)
    # Deleting a setting must not silently return both launches to their defaults.
    assert {
        'planning_pipeline', 'occupancy_backend', 'operation_o_sources', 'operation_lidar_ray_policy',
        'operation_payload_mask_padding_m', 'operation_atlas_mode', 'operation_search_mode',
        'operation_settled_geometry_policy_file', 'operation_search_session_max_bytes',
        'operation_post_place_completion_policy', 'operation_candidate_limit',
        'operation_max_native_candidates', 'trajectory_postprocess_backend', 'operation_cpp_decision',
        'operation_support_policy', 'operation_vertical_policy_file', 'min_support_ratio',
        'post_place_min_coverage_ratio',
    } <= shared.keys()
    sim = resolved_configuration(OBSERVED, tmp_path / 'simulation')
    run = tmp_path / 'hardware'
    options = dict(operation_search_mode='canonical') if canonical else {}
    _, nodes = expand(operation_run_dir=str(run), **options)
    launch = json.loads((run / 'launch.json').read_text())
    hw = FrozenOperation.restore(dict(resolved=launch['resolved'], sources=launch['setting_sources']),
                                 launch['operation_config_sha256'])
    assert Path(launch['deploy_asset_manifest']).name == 'site_asset_manifest.yaml'
    assert Path(launch['scene_config']).name == 'scene_tf_site_20261210.yaml'
    defaults = {} if canonical else dict(operation_search_mode='legacy', operation_settled_geometry_policy_file='')
    assert launch['hardware_defaults'] == defaults
    assert sim['operation_search_mode'] == 'canonical'
    assert sim['operation_settled_geometry_policy_file'] == 'builtin_1cm'
    for key in shared:
        assert sim.sources[key] == ARM_OPERATION_PROFILE, key
        assert hw[key] == defaults.get(key, sim[key]), key
        expected_source = 'hardware_default' if key in defaults else 'CLI' if key in options else ARM_OPERATION_PROFILE
        assert hw.sources[key] == expected_source, key
    assert {k for k in sim if k.startswith(('operation_connection_', 'operation_elevation_'))} <= shared.keys()

    monkeypatch.setattr(operation_launch, 'Node', dict)
    specs, runtime = operation_launch.operation_composition(sim, '<robot name="test"/>', '<robot/>')
    simulated = {spec['name']: spec['parameters'] for spec in specs}
    prepare = parameters(nodes['joint_operation_prepare'])
    motion = parameters(nodes['motion_planner'])
    for name, keys in {
            'joint_operation_prepare': ('connection_backend', 'connection_interface', 'connection_routing',
                'connection_reuse_graph', 'connection_direct_check', 'connection_random_seed',
                'connection_guide_repair_enabled', 'connection_max_edge_s', 'max_native_candidates',
                'max_branch_attempts', 'max_branch_attempts_per_candidate', 'placement_batch_size',
                'max_contact_proposals_per_direction', 'geometric_slot_limit', 'search_session_max_bytes',
                'search_allowed_orientations',
                'min_support_ratio', 'operation_ratios_sha256', 'trajectory_postprocess_backend',
                'max_preparation_budget_s', 'issued_plan_lifetime_s'),
            'snapshot_joint_path': ('connection_backend', 'connection_random_seed', 'connection_direct_check'),
            'observer_self_mask': ('payload_mask_padding_m',),
    }.items():
        left, right = parameters(simulated[name]), parameters(nodes[name])
        assert {k: left[k] for k in keys} == {k: right[k] for k in keys}
    simulated_prepare = parameters(simulated['joint_operation_prepare'])
    for node in (prepare, motion):
        assert node['search_mode'] == hw['operation_search_mode'] == launch['search_mode']
        assert node['canonical_phase_geometry'] is canonical
        assert node['settled_geometry_policy_file'] == (
            simulated_prepare['settled_geometry_policy_file'] if canonical else '')
    for key in ('min_support_ratio', 'release_observation_min_ratio', 'operation_o_sources',
                'observation_postprocess_backend', 'operation_post_place_views',
                'operation_post_place_completion_policy', 'operation_max_budget_s',
                'operation_source_refresh_attempts', 'max_preparation_budget_s'):
        assert motion[key] == runtime[key], key
    for key in ('elevation_stats', 'lidar_ray_policy', 'resolution_m'):
        assert (yaml.safe_load(Path(prepare['observer_config_file']).read_bytes())[key] ==
                yaml.safe_load(Path(runtime['observer_config_file']).read_bytes())[key])
    assert launch['hardware_clock_restrictions'] == dict(
        operation_cpp_decision='false', operation_support_policy='native_horizontal_contact_v1',
        operation_vertical_policy_file='')
    restrictions = launch['hardware_clock_restrictions']
    active = FrozenOperation.restore(launch['effective_operation'], launch['config_digest'])
    assert dict(active) == {**hw, **restrictions}
    assert active.sources == {**hw.sources, **dict.fromkeys(restrictions, 'hardware_clock')}
    assert {key for key in shared if active[key] != sim[key]} == restrictions.keys() | defaults.keys()
    assert prepare['simulation_cpp_decision'] is False
    assert prepare['support_policy'] == motion['support_policy'] == 'native_horizontal_contact_v1'
    assert not prepare['vertical_policy_file'] and not motion['vertical_policy_file']


def test_real_clock_consumers_accept_launch_and_keep_endpoint_guard(tmp_path, monkeypatch):
    """Construct both consumers without spinning an executor or starting any driver."""
    from rclpy.context import Context
    from rclpy.parameter import Parameter
    from luggage_planning.joint_operation.prepare_node import JointOperationPrepareNode

    monkeypatch.setenv('ROS_HOME', str(tmp_path))
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    _, nodes = expand(operation_run_dir=str(tmp_path / 'operation'))
    executable = Path(get_package_prefix('luggage_planning')) / 'lib/luggage_planning/motion_planner_node.py'
    planner_class = runpy.run_path(str(executable))['MotionPlannerNode']

    def overrides(name):
        return [Parameter(key, value=list(value) if isinstance(value, tuple) else value)
                for key, value in parameters(nodes[name]).items()]

    with ExitStack() as stack:
        context = Context()
        context.init(args=[], domain_id=182)
        stack.callback(context.try_shutdown)
        prepare = JointOperationPrepareNode(context=context, parameter_overrides=overrides('joint_operation_prepare'))
        stack.callback(prepare.destroy_node)
        planner = planner_class(context=context, parameter_overrides=overrides('motion_planner'))
        stack.callback(planner.destroy_node)
        runtime = planner._joint_operation
        assert runtime.motion.end_tolerance_rad == ENDPOINT_JOINT_TOLERANCE_RAD
        assert runtime.motion.hardware is not None
        assert runtime.ports.min_support_ratio == prepare.min_support_ratio
        assert runtime.ports.support_settings == prepare.support_settings


@pytest.mark.parametrize('distro', ['humble', 'jazzy'])
def test_packing_moveit_parameters(tmp_path, monkeypatch, distro):
    hardware = launch_module()
    monkeypatch.setenv('ROS_DISTRO', distro)
    monkeypatch.setattr(hardware, 'Node', dict)
    monkeypatch.setattr(newton_operation_launch, 'Node', dict)
    context = LaunchContext()
    context.launch_configurations.update(planning_pipeline='joint_operation',
        start_planning='true', use_moveit='true', scene_tf_config='/site')
    real = hardware._move_group(context)[0]['parameters'][0]
    runtime = dict(robot_description='<robot/>', robot_description_semantic='<robot/>',
                   frame_scene_revision='test')
    sim = newton_operation_launch._motion_nodes(
        resolved_configuration(OBSERVED, tmp_path), runtime)[0]['parameters'][0]
    for key in ('robot_description_planning', 'robot_description_kinematics',
                'moveit_simple_controller_manager'):
        assert real[key] == sim[key]
    for key in ('elfin_arm', 'planner_configs', 'path_tolerance', 'resample_dt', 'min_angle_change'):
        assert real['ompl'][key] == sim['ompl'][key]


def test_hardware_override_sources_and_digest(tmp_path):
    profile = tmp_path / 'custom.yaml'
    profile.write_text('operation_candidate_limit: 12\noperation_pipeline_mode: prefetched\n')
    run = tmp_path / 'operation'
    expand(operation_run_dir=str(run), profile_config=str(profile), operation_pipeline_mode='deduplicated')
    launch = json.loads((run / 'launch.json').read_text())
    assert launch['resolved']['operation_candidate_limit'] == '12'
    assert launch['setting_sources']['operation_candidate_limit'] == 'profile'
    assert launch['resolved']['operation_pipeline_mode'] == 'deduplicated'
    assert launch['setting_sources']['operation_pipeline_mode'] == 'CLI'
    launch['setting_sources']['operation_candidate_limit'] = 'default'
    with pytest.raises(ValueError, match='DIGEST'):
        FrozenOperation.restore(dict(resolved=launch['resolved'], sources=launch['setting_sources']),
                                launch['operation_config_sha256'])


@pytest.fixture(params=['package', 'checkout', 'copy'])
def shared_base(request, tmp_path):
    if request.param == 'package':
        return ARM_OPERATION_PROFILE
    source = ROOT / 'src/luggage_description/config/arm_operation_shared.yaml'
    if request.param == 'checkout':
        return str(source)
    # Exercise separate files even when the developer uses --symlink-install.
    copy = tmp_path / source.name
    copy.write_bytes(source.read_bytes())
    return str(copy)


@pytest.mark.parametrize('mode', ['legacy', 'batched'])
def test_noncanonical_mode_drops_inherited_spatial_default(tmp_path, mode, shared_base):
    site = tmp_path / 'site.yaml'
    site.write_text(f'extends: {shared_base}\n')
    run = tmp_path / 'run'
    _, nodes = expand(operation_run_dir=str(run), profile_config=str(site), operation_search_mode=mode)
    launch = json.loads((run / 'launch.json').read_text())
    assert launch['search_mode'] == mode
    assert launch['setting_sources']['operation_search_mode'] == 'CLI'
    assert launch['hardware_defaults'] == {'operation_settled_geometry_policy_file': ''}
    for name in ('joint_operation_prepare', 'motion_planner'):
        settings = parameters(nodes[name])
        assert settings['search_mode'] == mode
        assert settings['canonical_phase_geometry'] is False
        assert settings['settled_geometry_policy_file'] == ''


def test_hardware_can_disable_elevation_and_cpp_together(tmp_path):
    run = tmp_path / 'run'
    _, nodes = expand(operation_run_dir=str(run), operation_cpp_decision='false',
                      operation_elevation_stats_enabled='false')
    launch = json.loads((run / 'launch.json').read_text())
    assert launch['resolved']['operation_cpp_decision'] == 'false'
    assert launch['elevation_stats'] == {'enabled': False}
    assert parameters(nodes['joint_operation_prepare'])['simulation_cpp_decision'] is False


def test_shared_file_alias_does_not_opt_hardware_into_canonical(tmp_path):
    base = Path(get_package_share_directory('luggage_description')) / 'config/arm_operation_shared.yaml'
    site = tmp_path / 'site.yaml'
    site.write_text(f'extends: {base}\noperation_candidate_limit: 11\n')
    run = tmp_path / 'run'
    expand(operation_run_dir=str(run), profile_config=str(site))
    launch = json.loads((run / 'launch.json').read_text())
    assert launch['search_mode'] == 'legacy'
    assert launch['phase_geometry']['settled_geometry_policy_file'] == ''
    assert launch['resolved']['operation_candidate_limit'] == '11'


@pytest.mark.parametrize('source', ['CLI', 'profile'])
def test_calibration_replaces_inherited_spatial_default(tmp_path, source, shared_base):
    proof = tmp_path / 'proof'
    proof.write_text('synthetic calibration')
    model = tmp_path / 'calibration.json'
    model.write_text(json.dumps(dict(
        schema='settled-free-space-calibration-v1', scene_revision='scene', geometry_hash='geometry',
        config_digest='config', epoch='epoch', clock_domain='ros', sensor_ids=['lidar'],
        error_bound_xyz_m=[.01] * 3, valid_from_stamp_ns=1, valid_until_stamp_ns=2,
        calibration_artifacts=[[proof.name, hashlib.sha256(proof.read_bytes()).hexdigest()]])))
    site = tmp_path / 'site.yaml'
    calibration = dict(operation_settled_geometry_calibration_file=str(model))
    profile = dict(extends=shared_base, operation_search_mode='canonical')
    if source == 'profile':
        profile.update(calibration)
    site.write_text(yaml.safe_dump(profile))
    run = tmp_path / 'run'
    _, nodes = expand(operation_run_dir=str(run), profile_config=str(site),
                      **(calibration if source == 'CLI' else {}))
    launch = json.loads((run / 'launch.json').read_text())
    assert launch['setting_sources']['operation_search_mode'] == 'profile'
    assert launch['resolved']['operation_settled_geometry_policy_file'] == ''
    assert launch['setting_sources']['operation_settled_geometry_calibration_file'] == source
    for name in ('joint_operation_prepare', 'motion_planner'):
        settings = parameters(nodes[name])
        assert settings['canonical_phase_geometry'] is True
        assert settings['settled_geometry_policy_file'] == ''
        assert settings['settled_geometry_calibration_file'] == str(model)


@pytest.mark.parametrize('policy_source', ['CLI', 'profile'])
@pytest.mark.parametrize('mode, reason', [
    ('legacy', 'SETTLED_SPATIAL_SOURCE_REQUIRES_CANONICAL_MODE'),
    ('canonical', 'CONFLICTING_SPATIAL_ERROR_SOURCES'),
])
def test_explicit_spatial_conflicts_are_rejected(tmp_path, policy_source, mode, reason, shared_base):
    site = tmp_path / 'site.yaml'
    profile = dict(extends=shared_base, operation_search_mode=mode)
    cli = {}
    if mode == 'canonical':
        cli['operation_settled_geometry_calibration_file'] = str(tmp_path / 'calibration.json')
    target = cli if policy_source == 'CLI' else profile
    target['operation_settled_geometry_policy_file'] = 'builtin_1cm'
    site.write_text(yaml.safe_dump(profile))
    run = tmp_path / 'run'
    with pytest.raises(ValueError, match=reason):
        expand(operation_run_dir=str(run), profile_config=str(site), **cli)
    assert not run.exists()


@pytest.mark.parametrize('source', ['CLI', 'profile'])
def test_hardware_arm_override_reaches_consumers_and_receipts(tmp_path, source):
    site = tmp_path / 'site.yaml'
    chosen = dict(min_support_ratio='0.93', operation_candidate_limit='11', operation_post_place_views='0')
    site.write_text(yaml.safe_dump(chosen if source == 'profile' else dict(
        min_support_ratio=.75, operation_candidate_limit=22, operation_post_place_views=2)))
    run = tmp_path / 'run'
    _, nodes = expand(operation_run_dir=str(run), profile_config=str(site),
                      **(chosen if source == 'CLI' else {}))
    launch = json.loads((run / 'launch.json').read_text())
    effective = FrozenOperation.restore(launch['effective_operation'], launch['config_digest'])
    for key, value in chosen.items():
        assert launch['resolved'][key] == effective[key] == value
        assert launch['setting_sources'][key] == effective.sources[key] == source
    prepare = parameters(nodes['joint_operation_prepare'])
    motion = parameters(nodes['motion_planner'])
    assert prepare['min_support_ratio'] == motion['min_support_ratio'] == .93
    assert prepare['geometric_slot_limit'] == 11
    assert motion['operation_post_place_views'] == 0


@pytest.mark.parametrize('in_process', [False, True])
@pytest.mark.parametrize('budgets, expected', [({}, 2460.), (dict(
    operation_prepare_budget_s='90', operation_execution_budget_s='240'), 390.)])
def test_hardware_binding_lifetime_matches_issued_plan(tmp_path, in_process, budgets, expected):
    run = tmp_path / 'run'
    _, nodes = expand(operation_run_dir=str(run), pickup_in_process=str(in_process).lower(), **budgets)
    detector = nodes['pickup_pipeline_node.py' if in_process else 'luggage_detector']
    prepare = parameters(nodes['joint_operation_prepare'])
    assert detector['cloud_max_age_sec'] == 30.
    assert detector['frozen_suction_lifetime_s'] == prepare['issued_plan_lifetime_s'] == expected
    assert json.loads((run / 'launch.json').read_text())['issued_plan_lifetime_s'] == expected
