from contextlib import contextmanager
from dataclasses import dataclass
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

from .entity import Arrival


def resolved_configuration(profile, output, *, min_support_ratio=None, post_place_min_coverage_ratio=None,
                           eval_declared_size=False, eval_placement_inset_m=0., attachment_config=None):
    """The simulation size fixture always requires explicit opt-in."""
    from luggage_description.operation_ratios import ratio_overrides
    from ament_index_python.packages import get_package_share_directory
    from luggage_description.runtime_profile import load_profile
    from luggage_description.operation_defaults import resolve_operation
    overrides = ratio_overrides(min_support_ratio, post_place_min_coverage_ratio)
    overrides['operation_run_dir'] = str(output)
    if attachment_config is not None:
        from hashlib import sha256
        from luggage_description.payload_geometry.payload_envelope import LocalAxisMarginPolicy
        from luggage_planning.attachment.attachment_geometry_policy import load_attachment_geometry_policy
        source = Path(attachment_config).read_bytes()
        snapshot = output.parent / ('attachment-' + sha256(source).hexdigest() + '.yaml')
        with snapshot.open('xb') as stream:
            stream.write(source)
        limits = load_attachment_geometry_policy(snapshot)
        if (eval_declared_size or not isinstance(limits, LocalAxisMarginPolicy)
                or min(limits.longitudinal_margin_m, limits.lateral_margin_m) < .01):
            raise ValueError('NEWTON_LOCAL_AXIS_POLICY_REQUIRED')
        overrides['attachment_geometry_config'] = str(snapshot.resolve())
    if eval_declared_size:
        overrides['eval_declared_size'] = 'true'
    if eval_placement_inset_m:
        overrides['eval_placement_inset_m'] = str(float(eval_placement_inset_m))
    config = resolve_operation(get_package_share_directory('luggage_description'),
                               load_profile(profile), overrides)
    if config['attachment_geometry_config'] and attachment_config is None:
        raise ValueError('NEWTON_ATTACHMENT_CONFIG_REQUIRES_CLI')
    if config['eval_declared_size'] == 'true' and not eval_declared_size:
        raise ValueError('NEWTON_DECLARED_SIZE_REQUIRES_CLI')
    if float(config['eval_placement_inset_m']) and not (eval_placement_inset_m and eval_declared_size):
        raise ValueError('NEWTON_PLACEMENT_INSET_REQUIRES_CLI')
    if (config['operation_o_sources'] != 'lidar' or config['occupancy_backend'] != 'observer'
            or config['operation_lidar_ray_policy'] != 'bounded_surface'
            or config['operation_cpp_decision'] != 'true'
            or config['operation_vertical_policy_file'] != 'builtin_adaptive'):
        raise ValueError('NEWTON_NATIVE_VERTICAL_PROFILE_REQUIRED')
    return config


def frozen_configuration(output):
    from luggage_description.operation_defaults import FrozenOperation
    path = output.parent / 'operation_profile.json'
    config = FrozenOperation.restore(json.loads(path.read_text()), os.environ['NEWTON_CONFIG_SHA256'])
    if config['operation_run_dir'] != str(output):
        raise ValueError('NEWTON_OPERATION_DIRECTORY_MISMATCH')
    return config


@dataclass(frozen=True)
class SceneRobot:
    urdf: str
    floor_error_m: float
    self_mask_padding_m: float


def robot_description(robot, *, controller=False):
    """Project a parsed asset onto the robot elements used by this ROS consumer."""
    tags = {'material', 'link', 'joint'}
    if controller:
        tags.add('ros2_control')
    robot[:] = [child for child in robot if child.tag in tags]
    return ET.tostring(robot, encoding='unicode')


def scene_robot(root):
    """Keep both LiDAR bounds from the verified scene alongside its ROS projection."""
    from luggage_sim_runtime.newton_operation_launch import floor_range_error_m
    from luggage_sim_runtime.operation_launch import simulated_self_mask_error_bound
    scene = (root / 'fk/scene.urdf').read_text()
    floor = floor_range_error_m(scene)
    padding = simulated_self_mask_error_bound(scene)
    return SceneRobot(robot_description(ET.fromstring(scene)), floor, padding)


def semantic_for(robot_xml):
    """S20_with_camera SRDF renamed to the actual robot name (production rule)."""
    from ament_index_python.packages import get_package_share_directory
    path = (Path(get_package_share_directory('luggage_description'))
            / 'config/S20_with_camera.srdf')
    name = ET.fromstring(robot_xml).get('name')
    semantic = path.read_text().replace('name="elfin_s20_with_camera"',
                                        'name="%s"' % name, 1)
    if ('name="%s"' % name) not in semantic:
        raise ValueError('SRDF_ROBOT_NAME_MISMATCH')
    return semantic


GRAPH_PROCESSES = (
    'controller_manager_probe.py', 'observer_node', 'observer_self_mask_node',
    'placement_planner_node.py', 'grasp_local_check_node', 'snapshot_joint_path_node',
    'joint_operation_prepare_node.py', 'move_group', 'scene_manager_node.py',
    'motion_planner_node.py', 'validate_route_node',
)


def stop_child(children, name, process, request, timeout):
    row = children[name] = dict(pid=process.pid, requested_ns=None, forced=False)
    code = None
    try:
        code = process.poll()
        if code is None and request is not None:
            row['requested_ns'] = time.monotonic_ns()
            request()
            if name == 'robot_state_publisher' and type(getattr(process, 'returncode', None)) is int:
                row['requested_ns'] = None
            code = process.wait(timeout=timeout)
    except ProcessLookupError:
        row['requested_ns'] = None
        code = process.wait()
    except (OSError, subprocess.TimeoutExpired) as error:
        row['error'] = str(error)
    if code is None:
        row['forced'] = True
        try:
            if name != 'robot_state_publisher':
                process.terminate()
                code = process.wait(timeout=5 if name in ('physics', 'controller_manager') else 10)
        except (OSError, subprocess.TimeoutExpired) as error:
            row.setdefault('error', str(error))
        if code is None:
            try:
                process.kill()
                code = process.wait()
            except ProcessLookupError:
                code = process.wait()
            except OSError as error:
                row['error'] = str(error)
    row.update(stopped_ns=time.monotonic_ns(), exit_code=code)


def _require_children(folder, hello, graph, pids):
    receipt = json.loads((folder/'child_teardown.json').read_bytes())
    children = receipt['children']
    if (type(receipt['epoch']) is not int or receipt['epoch'] != hello['epoch']
            or type(receipt['bridge']) is not int or receipt['bridge'] != hello['bridge']
            or not isinstance(children, dict)
            or set(children) != {'physics', 'controller_manager', 'controller_spawner',
                                 'camera', 'lidar', 'robot_state_publisher'}):
        raise ValueError('bridge child inventory')
    for name, row in children.items():
        pid, start, end = row['pid'], row['requested_ns'], row['stopped_ns']
        codes = (0, -signal.SIGTERM) if name == 'robot_state_publisher' else (0,)
        if (type(pid) is not int or pid <= 0 or pid in pids or row['forced'] is not False or 'error' in row
                or type(row['exit_code']) is not int or row['exit_code'] not in codes
                or type(end) is not int or end <= 0
                or (start is not None if name == 'controller_spawner' else
                    type(start) is not int or not 0 < start <= end)):
            raise ValueError(f'{name}: {row}')
        pids.add(pid)
    worker, manager = children['physics'], children['controller_manager']
    tf = children['robot_state_publisher']
    if (type(hello['pid']) is not int or worker['pid'] != hello['pid']
            or manager['pid'] != int((folder/'manager.pid').read_text())
            or worker['stopped_ns'] > graph['requested_ns'] or manager['requested_ns'] < graph['stopped_ns']
            or children['controller_spawner']['stopped_ns'] > tf['requested_ns']
            or any(children[name]['requested_ns'] < manager['stopped_ns']
                   or children[name]['stopped_ns'] > tf['requested_ns'] for name in ('camera', 'lidar'))):
        raise ValueError('bridge child identity or lifetime')
    return children


def stop_process(process, *, record=None):
    code = process.poll()
    requested = None
    forced = False
    if code is None:
        requested = time.monotonic_ns()
        try:
            process.send_signal(signal.SIGINT)
            if type(getattr(process, 'returncode', None)) is int:
                requested = None
            code = process.wait(timeout=15.)
        except ProcessLookupError:
            requested = None
            code = process.wait()
        except (subprocess.TimeoutExpired, OSError):
            forced = True
            try:
                process.kill()
            except ProcessLookupError:
                pass
            code = process.wait()
    if record is not None:
        record.update(requested_ns=requested, stopped_ns=time.monotonic_ns(), exit_code=code, forced=forced)
    if requested is None or forced or code != 0:
        raise RuntimeError(f'GRAPH_TEARDOWN:requested={requested is not None} forced={forced} exit_code={code}')


def _graph_events(service, epoch):
    from launch.event_handler import BaseEventHandler
    from launch.events import Shutdown
    from launch.events.process import ProcessExited, SignalProcess

    facts = dict(epoch=epoch, bridge=os.getppid(), pid=os.getpid(), shutdown_ns=None,
                 forced=False, processes=[])

    class GraphEvents(BaseEventHandler):
        def handle(self, event, context):
            super().handle(event, context)
            if isinstance(event, Shutdown):
                if event.due_to_sigint:
                    facts['shutdown_ns'] = time.monotonic_ns()
                else:
                    facts['forced'] = True
            elif isinstance(event, SignalProcess):
                if event.signal_name != 'SIGINT':
                    facts['forced'] = True
            else:
                facts['processes'].append(dict(name=Path(event.cmd[0]).name, pid=event.pid,
                                               exit_code=event.returncode, exited_ns=time.monotonic_ns()))

    service.context.register_event_handler(GraphEvents(
        matcher=lambda event: isinstance(event, (Shutdown, SignalProcess, ProcessExited))))
    return facts


def _close_graph(process, output, epoch):
    status = {}
    try:
        stop_process(process, record=status)
    except RuntimeError as error:
        if not status:
            raise
        status['error'] = str(error).removeprefix('GRAPH_TEARDOWN:')
    if epoch is None:
        return
    pending = output/'graph_teardown.tmp'
    try:
        facts = json.loads(pending.read_bytes())
        if facts['pid'] != process.pid:
            raise ValueError('launcher identity')
        status['forced'] = status['forced'] or facts['forced']
    except (KeyError, TypeError, ValueError, OSError) as error:
        facts = dict(epoch=epoch, bridge=os.getpid(), pid=process.pid, error=str(error))
    facts.update(status)
    pending.write_text(json.dumps(facts))
    pending.replace(output/'graph_teardown.json')


def require_graph_teardown(folder):
    try:
        data = json.loads((folder/'operation/graph_teardown.json').read_bytes())
        hello = json.loads((folder/'hello.json').read_bytes())
        if 'error' in data:
            raise ValueError(data['error'])
        start, shutdown, end = data['requested_ns'], data['shutdown_ns'], data['stopped_ns']
        if (any(type(n) is not int or n <= 0 for n in
                (start, shutdown, end, data['pid'], data['bridge'], data['epoch']))
                or not start <= shutdown <= end or data['forced'] is not False
                or type(data['exit_code']) is not int or data['exit_code'] != 0
                or data['epoch'] != hello['epoch'] or data['bridge'] != hello['bridge']
                or data['pid'] == data['bridge']):
            raise ValueError('launcher')
        children = data['processes']
        if sorted(child['name'] for child in children) != sorted(GRAPH_PROCESSES):
            raise ValueError('process inventory')
        pids = {data['bridge'], data['pid']}
        for child in children:
            pid, exited = child['pid'], child['exited_ns']
            probe = child['name'] == GRAPH_PROCESSES[0]
            if (type(pid) is not int or pid <= 0 or pid in pids
                    or type(child['exit_code']) is not int or child['exit_code'] != 0
                    or type(exited) is not int or not 0 < exited <= end
                    or not (exited <= start if probe else exited >= shutdown)):
                raise ValueError(str(child))
            pids.add(pid)
        data['children'] = _require_children(folder, hello, data, pids)
        return data
    except (KeyError, OSError, TypeError, ValueError) as error:
        raise ValueError(f'GRAPH_TEARDOWN:{error}') from error


def launch_graph(assets, output, epoch=None):
    from launch import LaunchDescription, LaunchService
    from luggage_sim_runtime.newton_operation_launch import newton_operation_composition
    config = frozen_configuration(output)
    # MoveIt and TF must share the surveyed world_base, not the control
    # manager's base-relative model. Only the manager loads a control plugin.
    from research.newton_scene.motion_replay import model_inputs
    root, _ = model_inputs(assets)
    robot = scene_robot(root)
    nodes, runtime = newton_operation_composition(config, robot, semantic_for(robot.urdf))
    # The supervisor signals only this process. Forward SIGINT to
    # launched children instead of assuming a terminal signalled the group.
    service = LaunchService(argv=[], noninteractive=True)
    facts = _graph_events(service, epoch) if epoch is not None else None
    service.include_launch_description(LaunchDescription(nodes))
    (output / 'graph_ready').write_text(runtime['frame_scene_revision'])
    code = service.run()
    if facts is not None:
        (output/'graph_teardown.tmp').write_text(json.dumps(facts))
    return code


@contextmanager
def open_operation(output, assets, arrival, configuration, *, epoch=None):
    output = Path(output).resolve()
    if os.environ.get('ROS_DOMAIN_ID') != '88':
        raise ValueError('NEWTON_OPERATION_REQUIRES_DOMAIN_88')
    if output.exists():
        raise ValueError('operation_run_dir must be a fresh evidence directory')
    identity = Arrival(**arrival)
    from luggage_description.runtime_identity import scene_revision_from_path

    if os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise ValueError('NEWTON_OPERATION_REQUIRES_LOCALHOST')
    revision = scene_revision_from_path(configuration['scene_tf_config'])
    command = [sys.executable, '-m', __name__, str(Path(assets).resolve()), str(output)]
    if epoch is not None:
        command.append(str(epoch))
    graph = subprocess.Popen(command)
    try:
        deadline = time.monotonic() + 60.
        ready = output / 'graph_ready'
        while not ready.is_file() or not ready.stat().st_size:
            if graph.poll() is not None or time.monotonic() >= deadline:
                raise RuntimeError('Newton production graph failed to compose')
            time.sleep(.05)
        if ready.read_text() != revision:
            raise ValueError('operation graph scene mismatch')
        pending = output / 'arrival.tmp'
        pending.write_text(json.dumps(dict(schema='newton_operation_arrival_v1', **vars(identity),
                                           binding='next_spawn'), indent=2))
        pending.replace(output / 'arrival.json')
        yield graph
    except BaseException as primary:
        try:
            _close_graph(graph, output, epoch)
        except Exception as cleanup:
            raise primary from cleanup
        raise
    else:
        _close_graph(graph, output, epoch)


if __name__ == '__main__':
    if os.environ.get('ROS_DOMAIN_ID') != '88' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise SystemExit('isolated simulation only')
    raise SystemExit(launch_graph(Path(sys.argv[1]), Path(sys.argv[2]), *map(int, sys.argv[3:])))
