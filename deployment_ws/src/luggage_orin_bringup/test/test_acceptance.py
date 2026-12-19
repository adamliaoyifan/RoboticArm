"""Expand the actual acceptance commands without connecting to the cell."""
import json
import os
from pathlib import Path
import runpy
import shlex
import subprocess
from types import SimpleNamespace

import pytest
from ament_index_python import packages
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetLaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ros2launch.api.api import parse_launch_arguments

ROOT = Path(__file__).resolve().parents[4]
CLI = ROOT / 'deployment_ws/scripts/acceptance.sh'


def run(*args, success=True, cli=CLI):
    result = subprocess.run([cli, *args], text=True, capture_output=True,
                            env=dict(os.environ, ROS_DOMAIN_ID='174'))
    assert (result.returncode == 0) == success, result.stderr or result.stdout
    return result.stdout


def test_orin_acceptance_graph(tmp_path, monkeypatch):
    command = shlex.split(run('orin', '--dry-run').splitlines()[-1])
    assert command[1] == '--with-map'
    context = LaunchContext()
    context.launch_configurations.update(parse_launch_arguments(command[2:]))
    monkeypatch.setenv('ROBOTICARM_ROOT', str(ROOT))
    monkeypatch.setenv('ROS_HOME', str(tmp_path))
    sdk = tmp_path / 'lib'
    sdk.mkdir()
    (sdk / 'liblivox_lidar_sdk_shared.so').touch()
    monkeypatch.setenv('LIVOX_SDK_PREFIX', str(tmp_path))
    real = packages.get_package_share_directory
    monkeypatch.setattr(packages, 'get_package_share_directory',
                        lambda name: str(tmp_path) if name == 'livox_ros_driver2' else real(name))
    path = Path(real('luggage_orin_bringup')) / 'launch/orin_mapping.launch.py'
    nodes = {}

    def traverse(actions):
        for action in actions:
            if getattr(action, 'condition', None) and not action.condition.evaluate(context):
                continue
            if isinstance(action, Node):
                name = action.node_executable
                assert name not in nodes
                nodes[name] = action
            elif isinstance(action, (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction)):
                traverse(action.execute(context) or [])
            elif hasattr(action, 'entities'):
                traverse(action.entities)
            elif isinstance(action, SetLaunchConfiguration):
                action.execute(context)

    traverse(PythonLaunchDescriptionSource(str(path)).get_launch_description(context).entities)
    assert set(nodes) == {'realsense2_camera_node', 'd555_transport_adapter_node.py',
                          'livox_ros_driver2_node', 'observer_node', 'observer_self_mask_node',
                          'sensor_preprocessor_node.py', 'semantic_segmenter_node.py',
                          'semantic_point_filter_node.py', 'luggage_detector_node.py'}
    assert context.launch_configurations['semantic_device'] == 'cuda'
    assert context.launch_configurations['publish_suction_top_domain'] == 'true'


def test_plan_and_record_are_separate(tmp_path):
    output = run('plan', '--dry-run', '--run-dir', tmp_path/'plan')
    config = json.loads(output[output.index('{'):])
    assert not (tmp_path/'plan').exists()
    assert config['plan_only'] == 'true' and config['map_owner'] == 'external'
    assert config['operation_search_mode'] == 'canonical'
    assert all(config[key] == 'false' for key in ('start_executor', 'start_d555', 'start_perception'))
    assert 'monitor_only' in output
    run('plan', '--dry-run', '--run-dir', tmp_path, success=False)
    run('plan', '--dry-run', '--rate-hz', 'nan', success=False)


def test_feedback_requires_measured_current_but_allows_optional_command_gaps(monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT / 'deployment_ws/src/elfin_trajectory_executor'))
    check = runpy.run_path(str(CLI.with_suffix('.py')))['check_feedback']
    fields = {key: [0.] * 6 for key in ('q_rad', 'qd_rad_s', 'qdd_rad_s2', 'i_a')}
    fields.update(schema='elfin_cps_telemetry/v6', rate_hz_act=48.,
                  sample_ok={'acs': True, 'cur': True}, q_cmd_vel_source='sdk_missing',
                  i_cmd_source='none', joint_motion={'jerk_rad_s3': [0.] * 6,
                  'sources': {'vel': 'cps', 'acc': 'finite_diff', 'jerk': 'finite_diff'}})
    check([SimpleNamespace(data=json.dumps(fields))] * 2)
    fields['sample_ok']['cur'] = False
    with pytest.raises(SystemExit, match='反馈不完整'):
        check([SimpleNamespace(data=json.dumps(fields))] * 2)


def test_one_command_remote_only_starts_perception():
    output = run('plan', '--dry-run', '--orin-host', 'user@orin', '--orin-root', '/cell/robot arm')
    ssh = shlex.split(next(line for line in output.splitlines() if line.startswith('ssh ')))
    assert ssh[-2] == 'user@orin'
    assert shlex.split(ssh[-1]) == ['exec', 'env', 'ROS_DOMAIN_ID=174',
                                    '/cell/robot arm/deployment_ws/scripts/acceptance.sh', 'orin']
    run('plan', '--dry-run', '--orin-host', 'user@orin', success=False)


def test_remote_strict_policy_uses_remote_device_and_planner_digest():
    output = run('plan', '--dry-run', '--orin-host', 'user@orin', '--orin-root', '/cell/robot arm',
                 '--pickup-policy', 'strict')
    settings = json.loads(output.split('hardware_packing.launch.py ', 1)[1])
    ssh = shlex.split(next(line for line in output.splitlines() if line.startswith('ssh ')))
    remote = shlex.split(ssh[-1])
    # Execute only the dry-run CLI locally, using exactly the arguments sent over SSH.
    args = remote[remote.index('orin'):]
    command = shlex.split(run(*args, '--dry-run').splitlines()[-1])
    perception = dict(parse_launch_arguments(command[2:]))
    assert perception['pickup_policy'] == settings['pickup_policy'] == 'strict'
    assert perception['pickup_contact_hash'] == settings['pickup_contact_hash']
    assert settings['suction_contact_model_config'] not in remote
    run('orin', '--dry-run', '--pickup-policy', 'strict', '--pickup-contact-hash', '0'*64, success=False)


@pytest.mark.parametrize("extra", [[], ["--plane-study"]])
def test_g10_shortcut_rejects_launch_overrides(tmp_path, extra):
    result = subprocess.run([CLI, "g10", tmp_path, *extra, "start_executor:=true"],
                            capture_output=True, text=True)
    assert result.returncode == 2
    assert "--dry-run" in result.stderr


def test_record_exact_selection_and_defaults():
    def command(topics):
        return shlex.split(run('record', '--dry-run', '--topics', topics).splitlines()[-1])

    cmd = command('joint_states,cps_telemetry')
    assert cmd[:3] == ['ros2', 'bag', 'record']
    assert cmd[-2:] == ['/joint_states', '/elfin/cps_telemetry']
    assert '/tf' not in cmd and '-a' not in cmd
    full = command('acceptance')
    for topic in ('/joint_states', '/elfin/joint_motion', '/elfin/cps_telemetry',
                  '/camera/d555/aligned_depth_to_color/image_raw', '/livox/lidar',
                  '/uld_occ_observer/receipts', '/luggage/semantic/yolo_detections',
                  '/luggage/suction_top_domain_v2'):
        assert full.count(topic) == 1
    assert '/livox/lidar/zstd' not in full
    run('record', '--dry-run', '--topics', 'typo', success=False)
    run('orin', 'start_executor:=true', success=False)


def test_local_orin_read_only(tmp_path):
    cli = CLI.with_name('orin_plan.sh')
    path = tmp_path / 'plan'
    output = run('--dry-run', '--run-dir', path, cli=cli)
    config = json.loads(output[output.index('{'):])
    assert not path.exists() and 'ssh ' not in output
    assert config['plan_only'] == 'true' and config['map_owner'] == 'external'
    assert all(config[key] == 'false' for key in ('start_executor', 'start_d555', 'start_perception'))
    assert output.count('monitor_only') == 1
    command = shlex.split(next(line for line in output.splitlines() if line.startswith('env ')))
    assert command[:2] == ['env', 'ORIN_REQUIRE_JUMBO=1']
    assert command[2:] == shlex.split(run('orin', '--dry-run').splitlines()[-1])
    for key in ('scene_tf_config', 'observer_config_file'):
        assert key + ':=' + config[key] in command
    reuse = run('--plan-only', '--dry-run', '--run-dir', path, cli=cli)
    assert 'orin_perception.sh' not in reuse and 'ssh ' not in reuse
    assert json.loads(reuse[reuse.index('{'):]) == config
    run('--dry-run', '--orin-host', 'user@orin', '--orin-root', '/root', cli=cli, success=False)


def test_local_orin_requires_unique_owners(monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT / 'deployment_ws/src/elfin_trajectory_executor'))
    check = runpy.run_path(str(CLI.with_suffix('.py')))['check_owners']
    names = []
    counts = {}
    node = SimpleNamespace(get_node_names=lambda: names, count_publishers=lambda t: counts.get(t, 0))
    check(node, 'plan', [], 'start')
    for name in ('robot_state_publisher', 'container_tf_publisher', 'cps_telemetry', 'trajectory_executor'):
        names.append(name)
        with pytest.raises(SystemExit):
            check(node, 'plan', [], 'start')
        names.clear()
    with pytest.raises(SystemExit):
        check(node, 'plan', ['other'], 'start')
    counts.update({'/livox/lidar': 1, '/camera/d555/color/image_raw': 1})
    names.append('scene_assets')
    with pytest.raises(SystemExit) as error:
        check(node, 'plan', [], 'start')
    for item in ('scene_hardware.launch.py', 'scene_assets', *counts):
        assert item in str(error.value)
    with pytest.raises(SystemExit, match='scene_assets'):
        check(node, 'plan', [], 'existing')
    names.clear()
    with pytest.raises(SystemExit, match='receipts'):
        check(node, 'plan', [], 'existing')
    counts['/uld_occ_observer/receipts'] = 1
    check(node, 'plan', [], 'existing')
    counts['/livox/lidar'] = 2
    with pytest.raises(SystemExit, match='livox'):
        check(node, 'plan', [], 'existing')


def test_local_orin_process_failure_stops_sibling(tmp_path, monkeypatch):
    from launch.actions import ExecuteProcess
    monkeypatch.syspath_prepend(str(ROOT / 'deployment_ws/src/elfin_trajectory_executor'))
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    plan = runpy.run_path(str(CLI.with_suffix('.py')))['plan']
    # Use the real launch event loop with no ROS or hardware processes.
    monkeypatch.setattr(packages, 'get_package_share_directory', lambda name: str(tmp_path))
    monkeypatch.setattr('launch.actions.IncludeLaunchDescription', lambda *a, **kw: OpaqueFunction(
        function=lambda context: []))
    monitor = """import pathlib, sys, time
for _ in range(100):
    if pathlib.Path(sys.argv[1]).exists():
        sys.exit(1)
    time.sleep(0.05)
"""
    ready = tmp_path / 'ready'
    stopped = tmp_path / 'stopped'
    monkeypatch.setattr('launch_ros.actions.Node', lambda **kw: ExecuteProcess(
        cmd=['/usr/bin/python3', '-c', monitor, str(ready)], name='fake_monitor'))
    perception = """import pathlib, sys, time
try:
    pathlib.Path(sys.argv[1]).touch()
    time.sleep(10)
except KeyboardInterrupt:
    pathlib.Path(sys.argv[2]).touch()
"""
    args = SimpleNamespace(local_orin='start', robot_ip='unused', robot_port=1, rate_hz=50.)
    with pytest.raises(SystemExit, match='fake_monitor'):
        plan(args, {}, ['/usr/bin/python3', '-c', perception, str(ready), str(stopped)])
    assert stopped.exists()


def test_preflight_checks_graph_without_starting_plan(tmp_path, monkeypatch, capsys):
    import sys
    monkeypatch.syspath_prepend(str(ROOT / 'deployment_ws/src/elfin_trajectory_executor'))
    monkeypatch.setenv('HOME', str(tmp_path))
    monkeypatch.setenv('ROS_DOMAIN_ID', '7')
    monkeypatch.delenv('ROS_LOCALHOST_ONLY', raising=False)
    monkeypatch.setattr(sys, 'argv', ['acceptance.py', 'plan', '--local-orin', 'start', '--preflight'])
    main = runpy.run_path(str(CLI.with_suffix('.py')))['main']
    calls = []
    monkeypatch.setitem(main.__globals__, 'graph', lambda role, local_orin: calls.append((role, local_orin)))
    monkeypatch.setitem(main.__globals__, 'plan', lambda *args: pytest.fail('started planning'))
    main()
    assert calls == [('plan', 'start')]
    assert '检查通过' in capsys.readouterr().out
    assert not (tmp_path / 'robotarm_bags').exists()


def test_quick_guide_without_ros(tmp_path):
    result = subprocess.run([CLI], cwd=tmp_path, env={'PATH': '/usr/bin:/bin', 'ROS_DISTRO':'jazzy'},
                            text=True, capture_output=True, check=True)
    assert 'local --plan-only' in result.stdout
    assert 'web --port' in result.stdout
    assert run('--help') == run() == run('help')


def test_local_shortcuts_reuse_existing_commands(tmp_path):
    for mode in ([], ['--plan-only']):
        args = [*mode, '--dry-run', '--run-dir', tmp_path/'plan']
        assert run('local', *args) == run(*args, cli=CLI.with_name('orin_plan.sh'))
    assert not (tmp_path/'plan').exists()
    assert run('sensors', '--dry-run').strip() == (
        'ORIN_REQUIRE_JUMBO=1 ' + str(CLI.with_name('orin_perception.sh')))
    run('sensors', '--with-map', success=False)


def test_passive_web_forwarding(tmp_path):
    # Run against an echo-only viewer, without starting ROS or a socket.
    entry = tmp_path / CLI.name
    entry.write_bytes(CLI.read_bytes())
    entry.chmod(0o755)
    viewer = tmp_path / 'perception_web.sh'
    viewer.write_text('#!/bin/bash\nprintf "%s\\n" "$@"\n')
    viewer.chmod(0o755)
    assert run('web', '--port', '8788', '--scene', 'a b', cli=entry).splitlines() == [
        '--port', '8788', '--scene', 'a b']


def test_prepare_waits_for_matching_server_without_request(tmp_path, monkeypatch):
    import rclpy
    from luggage_msgs.srv import PrepareJointOperationV2
    from std_srvs.srv import Trigger

    monkeypatch.syspath_prepend(str(ROOT / 'deployment_ws/src/elfin_trajectory_executor'))
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', '173')
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    wait = runpy.run_path(str(CLI.with_suffix('.py')))['wait_for_prepare']
    rclpy.init(args=[])
    node = rclpy.create_node('joint_operation_prepare')
    name = '/joint_operation/prepare'
    calls = []

    def reject(request, response):
        calls.append(request)
        return response

    try:
        with pytest.raises(SystemExit, match='节点可见'):
            wait(node, timeout=.25)
        wrong = node.create_service(Trigger, name, reject)
        with pytest.raises(SystemExit, match='PrepareJointOperationV2'):
            wait(node, timeout=.3)
        node.destroy_service(wrong)

        def register():
            timer.cancel()
            node.create_service(PrepareJointOperationV2, name, reject)

        timer = node.create_timer(2.2, register)
        wait(node, timeout=6)
        assert timer.is_canceled()
        rclpy.spin_once(node, timeout_sec=.1)
        assert not calls
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_record_all_uses_continuous_recorder_defaults():
    def preview(*args):
        return shlex.split(run('record', '--dry-run', '--topics', 'all', *args).splitlines()[-1])

    full = preview()
    assert full[:3] == ['ros2', 'bag', 'record']
    assert full[full.index('-s') + 1] == 'mcap'
    assert '--include-hidden-topics' in full and '-x' not in full
    filtered = preview('--skip-invalid-d555', '--storage', 'sqlite3')
    assert '-x' in filtered and filtered[filtered.index('-s') + 1] == 'sqlite3'
    run('record', '--dry-run', '--topics', 's20', '--skip-invalid-d555', success=False)
