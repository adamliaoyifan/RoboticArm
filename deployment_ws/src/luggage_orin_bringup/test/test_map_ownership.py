"""Exercise installed launch descriptions without opening a device."""
import importlib.util
import json
import os
from pathlib import Path
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetLaunchConfiguration
import pytest
import yaml


def installed_launch(package, name):
    path = Path(get_package_share_directory(package)) / 'launch' / (name + '.launch.py')
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def launch_context(module, **values):
    context = LaunchContext()
    context.launch_configurations.update(values)
    entities = module.generate_launch_description().entities
    # Keep launch order. The pick graph applies ranker overrides before
    # declaring arguments, then resolves profile sentinels after them.
    profiled = any(isinstance(a, DeclareLaunchArgument) and a.name == 'profile_config'
                   for a in entities)
    profile_declared = False
    for action in entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
            profile_declared |= action.name == 'profile_config'
        elif profiled and isinstance(action, OpaqueFunction):
            for setting in action.execute(context) or ():
                setting.execute(context)
            if profile_declared:
                break  # Stop at profile resolution, before launching nodes.
    return context


def packing_context(run, **options):
    hardware = installed_launch('luggage_planning', 'hardware_pick')
    context = launch_context(
        hardware, planning_pipeline='joint_operation', frame_runtime='false',
        operation_run_dir=str(run), plan_only='true',
        start_d555='false', start_perception='false', **options)
    for gate in (hardware._profile_defaults, hardware._pipeline_gate, hardware._deploy_profile_gate):
        for action in gate(context):
            if isinstance(action, SetLaunchConfiguration):
                action.execute(context)
    return hardware, context


@pytest.mark.parametrize('explicit', [False, True])
def test_shared_base_deployment_gate_matches_installed_profile(tmp_path, explicit):
    from luggage_description.operation_defaults import ARM_OPERATION_PROFILE

    relative = 'config/arm_operation_shared.yaml'
    installed = Path(get_package_share_directory('luggage_description')) / relative
    checkout = Path(__file__).resolve().parents[4] / 'src/luggage_description' / relative
    copy = tmp_path / installed.name
    copy.write_bytes(checkout.read_bytes())
    assert not installed.samefile(copy) and installed.read_bytes() == copy.read_bytes()
    site = tmp_path / 'site.yaml'
    override = 'operation_search_mode: canonical\n' if explicit else ''
    arms = []
    for base in (installed, ARM_OPERATION_PROFILE, checkout, copy):
        site.write_text(f'extends: {base}\noperation_candidate_limit: 11\n{override}')
        _, context = packing_context(tmp_path / 'run', profile_config=str(site))
        assert Path(context.launch_configurations['deploy_manifest']).name == 'site_asset_manifest.yaml'
        arm = context._operation_config
        assert arm['operation_search_mode'] == ('canonical' if explicit else 'legacy')
        assert arm.sources['operation_search_mode'] == ('profile' if explicit else 'hardware_default')
        assert arm['operation_settled_geometry_policy_file'] == ('builtin_1cm' if explicit else '')
        assert arm['operation_candidate_limit'] == '11'
        arms.append(arm)
    for arm in arms[1:]:
        assert arm.receipt() == arms[0].receipt()
        assert arm.digest == arms[0].digest


@pytest.mark.parametrize('source', ['profile', 'CLI'])
@pytest.mark.parametrize('custom', [True, False])
def test_disabled_observer_settings_on_both_hosts(tmp_path, monkeypatch, source, custom):
    from luggage_mapping.observer import ObserverConfiguration
    from luggage_planning.deploy import hardware_packing_launch

    monkeypatch.setenv('ROS_HOME', str(tmp_path))
    monkeypatch.setattr(hardware_packing_launch, 'Node', dict)
    orin = installed_launch('luggage_orin_bringup', 'orin_mapping')
    monkeypatch.setattr(orin, 'Node', dict)
    default = Path(get_package_share_directory('uld_occ_observer')) / 'config/observer.yaml'
    base = yaml.safe_load(default.read_bytes())
    settings = dict(operation_elevation_stats_enabled='false', operation_lidar_ray_policy='recorded')
    profile = {}
    if custom:
        observer = tmp_path / 'custom.yaml'
        observer.write_text(yaml.safe_dump(dict(base, elevation_stats=dict(enabled=True),
                                               lidar_ray_policy='bounded_surface')))
        profile['observer_config_file'] = str(observer)
    if source == 'profile':
        profile.update(settings)
    site = tmp_path / 'site.yaml'
    site.write_text(yaml.safe_dump(profile))
    options = dict(profile_config=str(site), **(settings if source == 'CLI' else {}))
    run = tmp_path / 'run'
    hardware, context = packing_context(run, map_owner='external', **options)
    nodes = hardware._frame_nodes(context)
    reader = next(n for n in nodes if n['name'] == 'joint_operation_prepare')['parameters'][0]
    owner = orin._map_nodes(launch_context(orin, **options))[0]['parameters'][0]
    receipt = json.loads((run / 'launch.json').read_bytes())
    assert receipt['elevation_stats'] == {'enabled': False}
    for key, value in settings.items():
        assert receipt['effective_operation']['resolved'][key] == value
        assert receipt['setting_sources'][key] == source
    planning = ObserverConfiguration.load(reader['observer_geometry_file'], reader['observer_config_file'])
    remote = ObserverConfiguration.load(owner['geometry_file'], owner['config_file'])
    assert planning.config_digest == remote.config_digest
    assert not (planning.elevation_stats.enabled or remote.elevation_stats.enabled)
    assert not (planning.measured_top or remote.measured_top)
    effective = Path(reader['observer_config_file']).read_bytes()
    assert Path(owner['config_file']).read_bytes() == effective
    if not custom:
        assert effective == yaml.safe_dump(dict(base, resolution_m=.02)).encode()


def test_owner_inherits_local_surface_only_when_omitted(tmp_path):
    from luggage_description.deploy_manifest import SITE_SCENE
    from luggage_mapping.configuration import owner_configuration

    scene = Path(get_package_share_directory('luggage_description')) / SITE_SCENE
    stock = Path(get_package_share_directory('uld_occ_observer')) / 'config/observer.yaml'
    args = dict(backend='observer', scene=scene, artifact_root=tmp_path)
    legacy = owner_configuration(**args, observer_config=stock)
    assert owner_configuration(**args, observer_config=stock, lidar_local_surface=False) == legacy

    custom = tmp_path / 'custom.yaml'
    custom.write_text(yaml.safe_dump(dict(yaml.safe_load(stock.read_bytes()), lidar_local_surface=True)))
    inherited = owner_configuration(**args, observer_config=custom)
    assert inherited == owner_configuration(**args, observer_config=custom, lidar_local_surface=None)
    assert yaml.safe_load(Path(inherited.observer_config_file).read_bytes())['lidar_local_surface'] is True
    disabled = owner_configuration(**args, observer_config=custom, lidar_local_surface=False)
    effective = yaml.safe_load(Path(disabled.observer_config_file).read_bytes())
    assert effective.get('lidar_local_surface', False) is False


@pytest.mark.parametrize('host', ['planning', 'orin'])
@pytest.mark.parametrize('source,enabled,policy', [
    ('shared', False, 'bounded_surface'),
    ('profile', False, 'recorded'),
    ('CLI', False, 'recorded'),
    ('profile', False, 'bounded_surface'),
    ('CLI', False, 'bounded_surface'),
    ('CLI', True, 'recorded'),
    ('profile', True, 'bounded_surface'),
])
def test_local_surface_on_each_host(tmp_path, monkeypatch, host, source, enabled, policy):
    from luggage_planning.deploy import hardware_packing_launch

    monkeypatch.setenv('ROS_HOME', str(tmp_path))
    stock = Path(get_package_share_directory('uld_occ_observer')) / 'config/observer.yaml'
    custom = tmp_path / 'custom.yaml'
    custom.write_text(yaml.safe_dump(dict(yaml.safe_load(stock.read_bytes()), lidar_local_surface=not enabled)))
    profile = dict(observer_config_file=str(custom))
    settings = dict(operation_lidar_local_surface=str(enabled).lower(), operation_lidar_ray_policy=policy)
    if source == 'profile':
        profile.update(settings)
    elif source == 'CLI':
        profile['operation_lidar_local_surface'] = not enabled
    site = tmp_path / 'site.yaml'
    site.write_text(yaml.safe_dump(profile))
    options = dict(profile_config=str(site), **(settings if source == 'CLI' else {}))

    def stage():
        if host == 'orin':
            orin = installed_launch('luggage_orin_bringup', 'orin_mapping')
            monkeypatch.setattr(orin, 'Node', dict)
            owner = orin._map_nodes(launch_context(orin, **options))[0]['parameters'][0]
            return Path(owner['config_file'])
        monkeypatch.setattr(hardware_packing_launch, 'Node', dict)
        run = tmp_path / 'run'
        hardware, context = packing_context(run, map_owner='external', **options)
        nodes = hardware._frame_nodes(context)
        reader = next(n for n in nodes if n['name'] == 'joint_operation_prepare')['parameters'][0]
        receipt = json.loads((run / 'launch.json').read_bytes())
        assert receipt['effective_operation']['resolved']['operation_lidar_local_surface'] == str(enabled).lower()
        return Path(reader['observer_config_file'])

    if enabled and policy == 'bounded_surface':
        with pytest.raises(ValueError, match='CONFLICTING_LIDAR_SURFACE_POLICIES'):
            stage()
        return
    effective = yaml.safe_load(stage().read_bytes())
    assert effective.get('lidar_local_surface', False) is enabled
    assert effective.get('lidar_ray_policy', 'recorded') == policy


@pytest.mark.parametrize('location,history', [('local', 256), ('external', 256), ('external', 64)])
def test_installed_hardware_packing_owner_and_reader(tmp_path, monkeypatch, location, history):
    from luggage_description.operation_defaults import ARM_OPERATION_PROFILE
    from luggage_mapping.observer import ObserverConfiguration
    from luggage_planning.deploy import hardware_packing_launch

    options = {}
    if history == 64:
        site = tmp_path / 'site.yaml'
        site.write_text(f'extends: {ARM_OPERATION_PROFILE}\nmap_owner: external\n'
                        'operation_elevation_history_scans: 64\noperation_payload_mask_padding_m: 0.061\n')
        options['profile_config'] = str(site)
    monkeypatch.setenv('ROS_HOME', str(tmp_path))
    monkeypatch.setattr(hardware_packing_launch, 'Node', lambda **kwargs: kwargs)
    hardware, context = packing_context(tmp_path / 'run', map_owner=location, **options)
    nodes = hardware._frame_nodes(context)
    assert sum(n['name'] == 'uld_occ_observer' for n in nodes) == (location == 'local')
    assert sum(n['name'] == 'observer_self_mask' for n in nodes) == (location == 'local')
    if location == 'external':
        orin = installed_launch('luggage_orin_bringup', 'orin_mapping')
        monkeypatch.setattr(orin, 'Node', lambda **kwargs: kwargs)
        nodes.extend(orin._map_nodes(launch_context(orin, **options)))
    names = [n['name'] for n in nodes]
    assert names.count('uld_occ_observer') == names.count('observer_self_mask') == 1
    assert 'observer_depth' not in names
    params = {n['name']: n['parameters'][0] for n in nodes}
    reader = params['joint_operation_prepare']
    owner = params['uld_occ_observer']
    frontend = params['observer_self_mask']
    if location == 'external':
        assert owner['ingress_queue_capacity'] == owner['worker_queue_capacity'] == 1
    assert owner['cloud_topic'] == ''
    assert owner['lidar_cloud_topic'] == '/luggage/observation/lidar_points'
    assert frontend['lidar_input_topic'] == '/livox/lidar'
    assert frontend['lidar_frame'] == owner['lidar_frame'] == 'livox_frame'
    assert frontend['point_timestamp_unit'] == 'ns'
    assert frontend['deskew_enabled'] and frontend['require_payload_mask_barrier']
    for field in ('robot_description', 'robot_description_semantic'):
        assert frontend[field] == reader[field]
    observed = ObserverConfiguration.load(owner['geometry_file'], owner['config_file'])
    expected = ObserverConfiguration.load(reader['observer_geometry_file'], reader['observer_config_file'])
    assert observed.config_digest == expected.config_digest
    assert 'lidar_local_surface' not in yaml.safe_load(Path(owner['config_file']).read_bytes())
    assert observed.elevation_stats.history_scans == history
    assert frontend['payload_mask_padding_m'] == (.061 if history == 64 else .04)
    for field in ('geometry_file', 'config_file'):
        assert Path(owner[field]).read_bytes() == Path(reader['observer_' + field]).read_bytes()
    receipt = json.loads((tmp_path / 'run/launch.json').read_text())
    assert receipt['map_owner']['location'] == location


@pytest.mark.parametrize('placement', [True, False])
@pytest.mark.parametrize('location', ['local', 'external'])
def test_isolated_hardware_owner(tmp_path, monkeypatch, placement, location):
    monkeypatch.setenv('ROS_HOME', str(tmp_path))
    hardware = installed_launch('luggage_planning', 'hardware_pick')
    context = launch_context(hardware, map_owner=location, start_placement=str(placement).lower(),
                             start_d555='false', start_perception='false', frame_runtime='true')
    if placement:
        with pytest.raises(ValueError, match='LEGACY_SEGMENTED_ROUTING_RETIRED'):
            hardware._pipeline_gate(context)
        return
    hardware._pipeline_gate(context)
    monkeypatch.setattr(hardware, '_frame_runtime_params', lambda ctx: {'frame_runtime': True})
    monkeypatch.setattr(hardware, 'Node', lambda **kwargs: kwargs)
    nodes = hardware._frame_nodes(context)
    names = [n['name'] for n in nodes]
    assert names.count('uld_occ_observer') == (location == 'local')
    assert not {'placement_planner', 'trajectory_selector'}.intersection(names)
    params = {n['name']: n['parameters'][0] for n in nodes}
    assert params['vacuum_controller']['observer_payload_mask_barrier'] == (location == 'external')
    assert Path(params['motion_planner']['observer_geometry_file']).is_file()


@pytest.mark.parametrize('conflict', [
    {'occupancy_backend': 'grid_g'}, {'observer_input_mode': 'subscription'},
    {'observer_cloud_topic': '/camera/cloud'}, {'observer_optical_frame': 'depth'}])
def test_external_rejects_local_input(conflict):
    hardware = installed_launch('luggage_planning', 'hardware_pick')
    with pytest.raises(ValueError):
        hardware._pipeline_gate(launch_context(hardware, map_owner='external', **conflict))


def test_unrecognized_owner_cannot_fall_back_to_local():
    hardware = installed_launch('luggage_planning', 'hardware_pick')
    with pytest.raises(ValueError):
        hardware._pipeline_gate(launch_context(hardware, map_owner='externl'))


def test_record_attach_starts_only_bag(tmp_path):
    recorder = Path(__file__).resolve().parents[3] / 'scripts/record_site.sh'
    fake = tmp_path / 'ros2'
    fake.write_text('#!/bin/sh\nprintf "%s\\n" "$@"\n')
    fake.chmod(0o755)
    args = subprocess.check_output(
        ['bash', str(recorder), '-o', str(tmp_path), '--attach', '-n', 'case'],
        env=dict(os.environ, PICKUP_MODE='event', PATH=str(tmp_path) + os.pathsep + os.environ['PATH']),
        text=True).splitlines()
    assert args[:4] == ['bag', 'record', '-o', str(tmp_path / 'case')]
    assert {'/livox/lidar', '/joint_states', '/tf', '/uld_occ_observer/receipts',
            '/uld_occ_observer/validity', '/camera/d555/color/camera_info',
            '/camera/d555/aligned_depth_to_color/camera_info'} <= set(args)
