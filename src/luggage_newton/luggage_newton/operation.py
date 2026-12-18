from contextlib import contextmanager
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


def stop_process(process):
    if process.poll() is not None:
        return
    process.send_signal(signal.SIGINT)
    try:
        process.wait(timeout=15.)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait()


def launch_graph(assets, output):
    from launch import LaunchDescription, LaunchService
    from luggage_sim_runtime.newton_operation_launch import newton_operation_composition
    config = frozen_configuration(output)
    # MoveIt and TF must share the surveyed world_base, not the control
    # manager's base-relative model. Only the manager loads a control plugin.
    from research.newton_scene.motion_replay import model_inputs
    root, _ = model_inputs(assets)
    robot = (root / 'fk/scene.urdf').read_text()
    nodes, runtime = newton_operation_composition(config, robot, semantic_for(robot))
    # The supervisor signals only this process. Forward SIGINT to
    # launched children instead of assuming a terminal signalled the group.
    service = LaunchService(argv=[], noninteractive=True)
    service.include_launch_description(LaunchDescription(nodes))
    (output / 'graph_ready').write_text(runtime['frame_scene_revision'])
    return service.run()


@contextmanager
def open_operation(output, assets, arrival, configuration):
    output = Path(output).resolve()
    if os.environ.get('ROS_DOMAIN_ID') != '88':
        raise ValueError('NEWTON_OPERATION_REQUIRES_DOMAIN_88')
    if output.exists():
        raise ValueError('operation_run_dir must be a fresh evidence directory')
    identity = Arrival(**arrival)
    from contextlib import ExitStack
    from luggage_description.runtime_identity import scene_revision_from_path

    if os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise ValueError('NEWTON_OPERATION_REQUIRES_LOCALHOST')
    revision = scene_revision_from_path(configuration['scene_tf_config'])
    with ExitStack() as stack:
        graph = subprocess.Popen([sys.executable, '-m', __name__, str(Path(assets).resolve()),
                                  str(output)])
        stack.callback(stop_process, graph)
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


if __name__ == '__main__':
    if os.environ.get('ROS_DOMAIN_ID') != '88' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise SystemExit('isolated simulation only')
    raise SystemExit(launch_graph(*map(Path, sys.argv[1:])))
