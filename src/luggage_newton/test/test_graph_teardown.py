import json
import os
import signal
import subprocess
from unittest.mock import Mock

import pytest
import yaml

from luggage_newton import operation


@pytest.mark.parametrize('early,exit_code,timeout', [
    (0, 0, False), (-11, -11, False), (None, 2, False), (None, -9, False),
    (None, -9, True), (None, 0, True), (None, 0, False)])
def test_only_requested_graceful_graph_stop_succeeds(early, exit_code, timeout):
    graph = Mock()
    graph.poll.return_value = early
    graph.wait.side_effect = ([subprocess.TimeoutExpired('graph', 15)] if timeout else []) + [exit_code]
    if early is None and exit_code == 0 and not timeout:
        operation.stop_process(graph)
    else:
        with pytest.raises(RuntimeError, match='GRAPH_TEARDOWN'):
            operation.stop_process(graph)
    if early is None:
        graph.send_signal.assert_called_once_with(signal.SIGINT)
        assert graph.wait.call_count == 1 + int(timeout)
    else:
        graph.send_signal.assert_not_called()
    assert graph.kill.call_count == int(timeout)


@pytest.mark.parametrize('race', ['signal', 'kill'])
def test_graph_lost_between_poll_and_signal_is_reaped(race):
    graph = Mock()
    graph.poll.return_value = None
    if race == 'signal':
        graph.send_signal.side_effect = ProcessLookupError()
        graph.wait.return_value = 0
    else:
        graph.wait.side_effect = [subprocess.TimeoutExpired('graph', 15), -11]
        graph.kill.side_effect = ProcessLookupError()
    with pytest.raises(RuntimeError, match='GRAPH_TEARDOWN'):
        operation.stop_process(graph)
    assert graph.wait.call_count == (1 if race == 'signal' else 2)


@pytest.fixture
def graph(tmp_path, monkeypatch):
    from launch.events import Shutdown
    from launch.events.process import ProcessExited, SignalProcess

    output = tmp_path/'operation'
    monkeypatch.setenv('ROS_DOMAIN_ID', '88')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setattr('luggage_description.runtime_identity.scene_revision_from_path', lambda _: 'scene')
    service = Mock()
    events = operation._graph_events(service, 42)
    handler, = service.context.register_event_handler.call_args.args

    def emit(event):
        assert handler.matches(event)
        handler.handle(event, service.context)

    def exit_node(index, code=0):
        name = operation.GRAPH_PROCESSES[index]
        emit(ProcessExited(action=None, name=name, cmd=['/bin/' + name], cwd=None, env=None,
                           pid=10000 + index, returncode=code))

    def launch(command):
        output.mkdir()
        (output/'graph_ready').write_text('scene')
        exit_node(0)
        return process

    def shutdown(sig):
        assert sig == signal.SIGINT
        emit(Shutdown(due_to_sigint=True))
        for index in range(1, len(operation.GRAPH_PROCESSES)):
            exit_node(index)
        (output/'graph_teardown.tmp').write_text(json.dumps(events))

    process = Mock(pid=os.getpid())
    process.poll.return_value = None
    process.send_signal.side_effect = shutdown
    process.wait.return_value = 0
    monkeypatch.setattr(operation.subprocess, 'Popen', launch)
    worker = max(os.getpid(), os.getppid(), 11000) + 1
    (tmp_path/'hello.json').write_text(json.dumps(dict(bridge=os.getppid(), epoch=42, pid=worker)))
    return process, lambda: emit(SignalProcess(signal_number=signal.SIGTERM, process_matcher=lambda _: True))


def session(folder, epoch=42):
    return operation.open_operation(folder/'operation', folder, dict(model_name='box', generation=1),
                                    dict(scene_tf_config='scene'), epoch=epoch)


def bridge_children(folder, graph):
    hello = json.loads((folder/'hello.json').read_bytes())
    start, end = graph['requested_ns'], graph['stopped_ns']

    def child(index, requested, stopped):
        return dict(pid=hello['pid'] + index, requested_ns=requested, stopped_ns=stopped, exit_code=0, forced=False)

    children = dict(physics=child(0, start-2, start-1),
                    controller_manager=child(1, end+1, end+2),
                    controller_spawner=child(2, None, end+3),
                    lidar=child(3, end+4, end+5), camera=child(4, end+6, end+7),
                    robot_state_publisher=child(5, end+8, end+9))
    (folder/'manager.pid').write_text(str(children['controller_manager']['pid']))
    receipt = dict(bridge=hello['bridge'], epoch=hello['epoch'], children=children)
    (folder/'child_teardown.json').write_text(json.dumps(receipt))
    return receipt


@pytest.mark.parametrize('fault', ['none', 'missing', 'duplicate', 'early', 'probe', 'child_error',
                                   'pid', 'bridge', 'epoch', 'signal', 'forced', 'shutdown', 'truncated'])
def test_graph_receipt_reconciles_launch_and_every_process(graph, tmp_path, fault):
    process, escalate = graph
    with session(tmp_path) as child:
        assert child is process
        if fault == 'signal':
            escalate()
    path = tmp_path/'operation/graph_teardown.json'
    original = path.read_bytes()
    data = json.loads(original)
    children = data['processes']
    receipt = bridge_children(tmp_path, data)
    if fault == 'none':
        assert operation.require_graph_teardown(tmp_path) == dict(data, children=receipt['children'])
        assert path.read_bytes() == original
        return
    if fault == 'missing':
        children.pop()
    if fault == 'duplicate':
        children[-1] = children[1]
    if fault == 'early':
        children[2]['exited_ns'] = data['requested_ns'] - 1
    if fault == 'probe':
        children[0]['exit_code'] = 1
    if fault == 'child_error':
        children[-1]['exit_code'] = -11
    if fault == 'pid':
        children[2]['pid'] = children[1]['pid']
    if fault in ('bridge', 'epoch'):
        data[fault] += 1
    if fault == 'forced':
        data['forced'] = True
    if fault == 'shutdown':
        data['shutdown_ns'] = data['requested_ns'] - 1
    path.write_text('{' if fault == 'truncated' else json.dumps(data))
    with pytest.raises(ValueError, match='GRAPH_TEARDOWN'):
        operation.require_graph_teardown(tmp_path)


@pytest.mark.parametrize('fault', ['crash', 'kill', 'nonzero', 'interrupted_write'])
def test_second_fault_does_not_replace_stream_failure(graph, tmp_path, fault):
    process, _ = graph
    if fault == 'crash':
        process.poll.return_value = -11
    elif fault == 'kill':
        process.wait.side_effect = [subprocess.TimeoutExpired('graph', 15), -9]
    elif fault == 'nonzero':
        process.wait.return_value = 1
    else:
        process.send_signal.side_effect = lambda _: (tmp_path/'operation/graph_teardown.tmp').write_text('{')
    with pytest.raises(RuntimeError, match='primary error'):
        with session(tmp_path):
            raise RuntimeError('primary error')
    with pytest.raises(ValueError, match='GRAPH_TEARDOWN'):
        operation.require_graph_teardown(tmp_path)


def test_bounded_session_does_not_require_new_receipt(graph, tmp_path):
    process, _ = graph
    with session(tmp_path, epoch=None):
        process.poll.return_value = -11
    assert not (tmp_path/'operation/graph_teardown.json').exists()


@pytest.mark.parametrize('fault', [
    'absent', 'missing', 'unknown', 'bridge', 'epoch', 'physics', 'manager', 'duplicate', 'launcher',
    'premature', 'forced', 'error', 'signal', 'status', 'spawner', 'order', 'worker_late', 'manager_early',
    'lidar_early', 'camera_late', 'spawner_late'])
def test_bridge_receipt_binds_child_identity_status_and_lifetime(graph, tmp_path, fault):
    with session(tmp_path):
        pass
    data = json.loads((tmp_path/'operation/graph_teardown.json').read_bytes())
    receipt = bridge_children(tmp_path, data)
    rows = receipt['children']
    tf = rows['robot_state_publisher']
    if fault == 'missing':
        del rows['camera']
    elif fault == 'unknown':
        rows['other'] = dict(tf, pid=tf['pid'] + 1)
    elif fault in ('bridge', 'epoch'):
        receipt[fault] += 1
    elif fault == 'physics':
        rows['physics']['pid'] += 10
    elif fault == 'manager':
        (tmp_path/'manager.pid').write_text('1')
    elif fault == 'duplicate':
        tf['pid'] = rows['camera']['pid']
    elif fault == 'launcher':
        tf['pid'] = data['processes'][0]['pid']
    elif fault == 'premature':
        tf['requested_ns'] = None
    elif fault == 'forced':
        tf['forced'] = True
    elif fault == 'error':
        rows['physics']['error'] = 'stop failed'
    elif fault == 'signal':
        rows['controller_manager']['exit_code'] = -signal.SIGTERM
    elif fault == 'status':
        rows['lidar']['exit_code'] = False
    elif fault == 'spawner':
        rows['controller_spawner']['requested_ns'] = data['stopped_ns']
    elif fault == 'order':
        tf['stopped_ns'] = tf['requested_ns'] - 1
    elif fault == 'worker_late':
        rows['physics']['stopped_ns'] = data['requested_ns'] + 1
    elif fault == 'manager_early':
        rows['controller_manager']['requested_ns'] = data['stopped_ns'] - 1
    elif fault == 'lidar_early':
        rows['lidar']['requested_ns'] = rows['controller_manager']['stopped_ns'] - 1
    elif fault in ('camera_late', 'spawner_late'):
        name = 'camera' if fault == 'camera_late' else 'controller_spawner'
        rows[name]['stopped_ns'] = tf['requested_ns'] + 1
    path = tmp_path/'child_teardown.json'
    if fault == 'absent':
        path.unlink()
    else:
        path.write_text(json.dumps(receipt))
    with pytest.raises(ValueError, match='GRAPH_TEARDOWN'):
        operation.require_graph_teardown(tmp_path)


@pytest.mark.parametrize('fault', [
    'clean', 'sigterm', 'early', 'lost', 'race', 'status', 'timeout', 'spawner', 'active_spawner',
    'camera', 'lidar', 'broken_pipe', 'primary'])
def test_sensor_cleanup_checks_every_child(graph, tmp_path, monkeypatch, fault):
    from luggage_newton import bridge, sensors
    from research.newton_scene import motion_replay

    with session(tmp_path):
        pass
    data = json.loads((tmp_path/'operation/graph_teardown.json').read_bytes())
    rows = bridge_children(tmp_path, data)['children']
    hello = json.loads((tmp_path/'hello.json').read_bytes())
    (tmp_path/'fk').mkdir()
    (tmp_path/'fk/scene.urdf').write_text(
        '<robot><link name="world"/><gazebo><sensor name="mid360s"><lidar><range>'
        '<resolution>0.01</resolution></range></lidar></sensor></gazebo><ros2_control/></robot>')
    monkeypatch.setattr(motion_replay, 'model_inputs', lambda _: (tmp_path, {}))
    monkeypatch.setattr(sensors, 'get_package_prefix', lambda _: str(tmp_path))
    monkeypatch.setattr(sensors, 'static_frames', Mock())
    monkeypatch.setattr(sensors, 'receive', Mock(side_effect=[dict(ready=k, epoch=hello['epoch'])
                                                             for k in ('camera', 'lidar')]))
    send = Mock()
    monkeypatch.setattr(sensors, 'send', send)
    processes = {}
    for name in ('robot_state_publisher', 'camera', 'lidar', 'controller_spawner'):
        process = processes[name] = Mock(pid=rows.pop(name)['pid'], returncode=None)
        process.poll.return_value = None
        process.wait.return_value = 0
    monkeypatch.setattr(subprocess, 'Popen', Mock(side_effect=processes.values()))
    tf, camera, lidar, spawner = processes.values()
    spawner.poll.return_value = 0
    if fault == 'early':
        tf.poll.return_value = 0
    elif fault == 'sigterm':
        tf.wait.return_value = -signal.SIGTERM
    elif fault == 'lost':
        tf.terminate.side_effect = ProcessLookupError()
    elif fault == 'race':
        tf.terminate.side_effect = lambda: setattr(tf, 'returncode', 0)
    elif fault in ('status', 'primary'):
        tf.wait.return_value = 6
    elif fault == 'timeout':
        tf.wait.side_effect = [subprocess.TimeoutExpired('tf', 10), -signal.SIGKILL]
    elif fault == 'spawner':
        spawner.poll.return_value = 6
    elif fault == 'active_spawner':
        spawner.poll.return_value = None
    elif fault == 'camera':
        camera.wait.return_value = -signal.SIGTERM
    elif fault == 'lidar':
        lidar.poll.return_value = 0
    elif fault == 'broken_pipe':
        send.side_effect = [None, None, BrokenPipeError(), None]
    context = sensors.sensors(None, tmp_path, tmp_path, hello, 'both', children=rows)
    if fault == 'primary':
        with pytest.raises(RuntimeError, match='stream failed'), context:
            raise RuntimeError('stream failed')
    else:
        with context:
            pass
    params = yaml.safe_load((tmp_path/'transforms.yaml').read_bytes())
    tf_params = params['robot_state_publisher']['ros__parameters']
    assert tf_params['robot_description'] == operation.scene_robot(tmp_path).urdf
    bridge._finish_children(tmp_path, hello, rows, None)
    assert all(p.poll.called and (p.poll.return_value is not None or p.wait.called) for p in processes.values())
    assert tf.kill.called == (fault == 'timeout')
    if fault in ('clean', 'sigterm'):
        assert operation.require_graph_teardown(tmp_path)['children'] == rows
    else:
        with pytest.raises(ValueError, match='GRAPH_TEARDOWN'):
            operation.require_graph_teardown(tmp_path)
