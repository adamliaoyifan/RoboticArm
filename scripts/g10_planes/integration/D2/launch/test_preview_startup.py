"""Exercise the installed launch callbacks and Web Lite admission without a DDS participant."""
from concurrent.futures import Future
from hashlib import sha256
import importlib.util
import json
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import time
from types import SimpleNamespace
from unittest.mock import Mock

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
import pytest
from rclpy.parameter import Parameter
from ros2launch.api.api import parse_launch_arguments
from uld_occ_observer.msg import UpdateReceipt
from uld_occ_observer.srv import GetValidity

from luggage_mapping.configuration import lidar_dependencies, owner_configuration
from luggage_mapping.prescan import FILES, digest
from luggage_planning.deploy import hardware_packing_launch
from packing_review import study_launch, study_web

ROOT = Path(__file__).resolve().parents[5]
OBSERVER = ROOT / 'src/uld_occ_observer/config/observer.yaml'
OBSERVER_NODE = '/uld_occ_observer/uld_occ_observer'


def load_launch(path):
    spec = importlib.util.spec_from_file_location(path.stem, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    module.Node = lambda **kwargs: kwargs
    return module


def map_nodes(module, **args):
    context = LaunchContext()
    context.launch_configurations.update(scene_tf_config=str(study_launch.SCENE),
        observer_config_file=str(OBSERVER), structure_calibration_file='',
        structure_sensor_mount_id='', cargo_map_resolution_m='')
    context.launch_configurations.update(args)
    return {row['name']: row['parameters'][0] for row in module._map_nodes(context)}


def make_prescan(mapping, folder):
    """Real scene, model and mask fingerprints. The native map bytes are opaque to launch."""
    mask = map_nodes(mapping)['observer_self_mask']
    xml, semantic = mask['robot_description'], mask['robot_description_semantic']
    owner = owner_configuration(backend='observer', scene=str(study_launch.SCENE),
                                observer_config=str(OBSERVER))
    deps = lidar_dependencies(owner, xml, self_mask=mask)
    folder.mkdir()
    shutil.copyfile(study_launch.SCENE, folder/'scene.yaml')
    shutil.copyfile(owner.geometry_file, folder/'geometry.yaml')
    shutil.copyfile(owner.observer_config_file, folder/'observer.yaml')
    (folder/'surface.npz').touch()
    (folder/'map.checkpoint').write_bytes(b'offline launch fixture')
    identity = dict(epoch=1, map_revision=10, observed_revision=10, last_integrated_stamp_ns=1000,
                    clock_domain='ros', initialization_id='', verified_empty_sha256='',
                    geometry_hash=deps['geometry_hash'], config_digest=deps['config_digest'])
    meta = dict(schema='orin_prescan_v2', owner_id='original', identity=identity,
                checkpoint_sha256=digest(folder/'map.checkpoint'), lidar_dependencies=deps,
                model_sha256=sha256((xml+semantic).encode()).hexdigest(),
                calibration_sha256=deps['calibration_sha256'])
    (folder/'metadata.json').write_text(json.dumps(meta))
    (folder/'SHA256SUMS').write_text(''.join(f'{digest(folder/name)}  {name}\n' for name in FILES))
    return meta


def compose(tmp_path, folder, mapping, monkeypatch):
    command = [ROOT/'deployment_ws/scripts/acceptance.sh', 'g10', folder, '--plane-study', '--dry-run']
    with subprocess.Popen(command, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                          start_new_session=True) as process:
        try:
            output, _ = process.communicate(timeout=30)
        except subprocess.TimeoutExpired:
            process.kill()
            output, _ = process.communicate()
            (tmp_path/'dry-run.log').write_text(output)
            raise
    (tmp_path/'dry-run.log').write_text(output)
    assert process.returncode == 0, output
    with pytest.raises(ProcessLookupError):
        os.killpg(process.pid, 0)

    settings = json.loads(output.split('hardware_packing.launch.py ', 1)[1])
    assert settings['plan_only'] == 'true' and settings['start_executor'] == 'false'
    assert settings['map_owner'] == 'external' and settings['pickup_policy'] == 'g10'
    run = Path(settings['operation_run_dir'])
    assert run.is_relative_to(tmp_path) and not run.exists()
    monkeypatch.setenv('G10_STUDY_RUN', str(run))
    perception = shlex.split(next(line for line in output.splitlines() if line.startswith('env ')))
    args = dict(parse_launch_arguments(perception[perception.index('--with-map') + 1:]))
    for key in ('pickup_policy', 'pickup_contact_hash', 'preview_profile_sha256'):
        assert args[key] == settings[key]
    observer = map_nodes(mapping, **args)['uld_occ_observer']
    ctx = LaunchContext()
    ctx.launch_configurations.update(settings, planning_pipeline='joint_operation', frame_runtime='false',
                                     start_placement='false', start_placement_prior='false',
                                     collision_margin_m='.05', vertical_collision_margin_m='.05')
    for key in ('initial_checkpoint', 'initial_checkpoint_sha256'):
        observer[key] = observer[key].evaluate(ctx)
    hardware = load_launch(Path(get_package_share_directory('luggage_planning'))/'launch/hardware_pick.launch.py')
    monkeypatch.setattr(hardware_packing_launch, 'Node', lambda **kwargs: kwargs)
    hardware._pipeline_gate(ctx)
    for action in hardware._execution_gate(ctx):
        action.execute(ctx)
    assert ctx.launch_configurations['start_executor'] == 'false'
    nodes = hardware._frame_nodes(ctx) + hardware._move_group(ctx)
    assert any('luggage_planning.joint_operation.study_node' in n.get('arguments', ()) for n in nodes)
    params = {'/'+n['name']: {key: value for block in n['parameters'] for key, value in block.items()}
              for n in nodes if n.get('name') in ('vacuum_controller', 'move_group', 'joint_operation_prepare')}
    assert params['/vacuum_controller']['backend'] == 'stub'
    assert params['/move_group']['allow_trajectory_execution'] is False
    params[OBSERVER_NODE] = observer
    return run, params


class Graph:
    """Only parameter and validity reads may complete. No action or planning requests."""
    def __init__(self, params, meta, case):
        self.params = params
        self.calls = []
        self.receipts = []
        self.nodes = [('uld_occ_observer', '/uld_occ_observer'),
                      ('move_group', '/'), ('vacuum_controller', '/'), ('joint_operation_prepare', '/')]
        self.validity = GetValidity.Response(state='VALID', reset_id=meta['checkpoint_sha256'],
            epoch=2, map_revision=11, observed_revision=11, last_integrated_stamp_ns=2000,
            geometry_hash=meta['identity']['geometry_hash'], config_digest=meta['identity']['config_digest'])
        if case == 'no_external_map':
            self.nodes.remove(('uld_occ_observer', '/uld_occ_observer'))
        elif case == 'nonstub':
            params['/vacuum_controller']['backend'] = 'hardware'
        elif case == 'executor':
            self.nodes.append(('trajectory_executor', '/'))
        elif case == 'expired_digest':
            self.validity.reset_id = '0' * 64

    def get_node_names_and_namespaces(self):
        return self.nodes

    def get_publishers_info_by_topic(self, topic):
        assert topic == '/uld_occ_observer/receipts'
        if ('uld_occ_observer', '/uld_occ_observer') not in self.nodes:
            return []
        return [SimpleNamespace(node_name='uld_occ_observer', node_namespace='/uld_occ_observer',
                                endpoint_gid=bytes([1]*24))]

    def get_service_names_and_types_by_node(self, name, namespace):
        if name != 'uld_occ_observer':
            return []
        return [('/uld_occ_observer/'+key, []) for key in (
            'get_validity', 'get_snapshot', 'read_cells', 'read_surface', 'read_cargo_geometry', 'release_snapshot')]

    def create_subscription(self, message, topic, callback, qos):
        if topic == '/uld_occ_observer/receipts' and self.get_publishers_info_by_topic(topic):
            receipt = UpdateReceipt(status='INTEGRATED', accepted_points=1, hit_keys=1)
            for key in ('epoch', 'map_revision', 'observed_revision', 'last_integrated_stamp_ns',
                        'config_digest', 'geometry_hash'):
                setattr(receipt.identity, key, getattr(self.validity, key))
            self.receipts.append(dict(status=receipt.status, epoch=receipt.identity.epoch,
                                      revision=receipt.identity.map_revision))
            callback(receipt)

    def create_client(self, service, name):
        def call(request):
            self.calls.append(name)
            future = Future()
            if name == '/uld_occ_observer/get_validity':
                future.set_result(self.validity)
            else:
                assert name.endswith('/get_parameters')
                values = self.params[name.removesuffix('/get_parameters')]
                future.set_result(service.Response(values=[
                    Parameter(key, value=values[key]).get_parameter_value() for key in request.names]))
            return future
        return SimpleNamespace(call_async=call, wait_for_service=lambda timeout_sec: True)


@pytest.mark.parametrize('case,reason', [
    ('ready', None),
    ('no_external_map', 'UNIQUE_OBSERVER_PUBLISHER_REQUIRED'),
    ('nonstub', 'PLAN_ONLY_GRAPH_REQUIRED'),
    ('executor', 'PLAN_ONLY_GRAPH_REQUIRED'),
    ('expired_digest', '当前地图与预扫描来源不符'),
])
def test_preview(tmp_path, monkeypatch, case, reason):
    for name in ('HOME', 'XDG_RUNTIME_DIR', 'ROS_HOME'):
        monkeypatch.setenv(name, str(tmp_path))
    mapping = load_launch(ROOT/'deployment_ws/src/luggage_orin_bringup/launch/orin_mapping.launch.py')
    folder = tmp_path/'native scan'
    meta = make_prescan(mapping, folder)
    run, params = compose(tmp_path, folder, mapping, monkeypatch)
    graph = Graph(params, meta, case)
    executor = Mock(spin_once=lambda timeout_sec: time.sleep(timeout_sec))
    graph.destroy_node = Mock()
    shutdown = Mock()
    monkeypatch.setattr('rclpy.init', lambda args: None)
    monkeypatch.setattr('rclpy.create_node', lambda name: graph)
    monkeypatch.setattr('rclpy.try_shutdown', shutdown)
    monkeypatch.setattr('rclpy.executors.SingleThreadedExecutor', lambda: executor)
    monkeypatch.setattr('rclpy.action.graph.get_action_server_names_and_types_by_node', lambda *args: [])
    args = SimpleNamespace(prescan=folder, scene=study_launch.SCENE, port=8789)
    actual = None
    opened = False
    record = dict(study_launch.pin(folder), run=str(run))
    with study_launch.register('local', record):
        try:
            with study_web.open_backend(args):
                opened = True
                assert study_launch.active('web')['run'] == str(run)
        except ValueError as error:
            actual = str(error)
    for role in ('local', 'web'):
        with pytest.raises(ValueError, match='STUDY_NOT_RUNNING'):
            study_launch.active(role)
    graph.destroy_node.assert_called_once()
    executor.shutdown.assert_called_once()
    shutdown.assert_called_once()
    launch = json.loads((run/'launch.json').read_text())
    result = dict(case=case, nodes=graph.nodes, backend=params['/vacuum_controller']['backend'],
                  map_owner=launch['map_owner']['location'], profile=launch['profile_sha256'],
                  receipts=graph.receipts, motion_authorized=launch['startup_authorizes_motion'],
                  checkpoint=record['checkpoint'], live_reset=graph.validity.reset_id,
                  calls=graph.calls, preview=opened, reason=actual, clean_exit=True)
    (tmp_path/'case.json').write_text(json.dumps(result, ensure_ascii=False)+'\n')
    print(json.dumps(result, ensure_ascii=False))
    assert opened == (reason is None)
    if reason is None:
        assert actual is None and graph.receipts
    else:
        assert actual and reason in actual
