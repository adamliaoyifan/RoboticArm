"""Exercise installed launch descriptions without opening a device."""
import importlib.util
import json
import os
from pathlib import Path
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction
import pytest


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
    hardware = installed_launch('luggage_planning', 'hardware_pick')
    context = launch_context(
        hardware, planning_pipeline='joint_operation', frame_runtime='false',
        operation_run_dir=str(tmp_path / 'run'), plan_only='true',
        start_d555='false', start_perception='false', map_owner=location, **options)
    for setting in hardware._profile_defaults(context):
        setting.execute(context)
    hardware._pipeline_gate(context)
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
