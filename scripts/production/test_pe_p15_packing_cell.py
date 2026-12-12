"""Cell effects are synthetic. These checks grant no live planning or motion authority."""
from hashlib import sha256
import json
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

import pytest
from ament_index_python.packages import get_package_share_directory

from luggage_planning.deploy.newton_ports import MapReceipt, NewtonSequence
from luggage_planning.joint_operation.cycle import Phase
from research.packing_newton.cell import ControlSession


def pointer(path):
    return dict(path=str(path), sha256=sha256(path.read_bytes()).hexdigest())


def snapshot(i):
    return dict(epoch='1', revision=i+7, stamp_ns=100+i, content_sha256=sha256(str(i).encode()).hexdigest(),
                cargo=dict(initial='retained', **{f'item-{j}':f'geometry-{j}' for j in range(1, i+1)}))


def scenario(folder, fault=None):
    scene = Path(get_package_share_directory('luggage_description')) / 'config/scene_tf_deploy_update.yaml'
    data = dict(schema='newton-cell-v1', scene=pointer(scene), mode='recorded-effects', initial_map=snapshot(0),
                search_mode='batched', arrivals=[])
    for i in range(1, 4):
        name, digest, request = f'arrival-{i}', f'plan-{i}', f'request-{i}'
        prior = snapshot(i-1)
        prepared = dict(request_id=request, plan_digest=digest, certificate_id='checked',
                        epoch='1', revision=prior['revision'], map_sha256=prior['content_sha256'],
                        cargo_id=f'item-{i}', cargo_digest=f'geometry-{i}')
        executed = dict(request_id=request, plan_digest=digest, ok=True, reason='ok', terminal=True, holding=False)
        observed = snapshot(i)
        effects = dict(arrival_id=name, prepared=prepared, executed=executed, observed=observed,
                       published_cargo=dict(observed['cargo']), post_release_plan_digest=digest,
                       returned_plan_digest=digest, position_ranking={})
        if i == 2:
            if fault == 'duplicate':
                name = 'arrival-1'
            if fault == 'stale':
                prepared['revision'] -= 1
            if fault == 'lost':
                effects['post_release_plan_digest'] = ''
            if fault == 'payload':
                executed['holding'] = None
            if fault == 'cargo':
                observed['cargo'].pop('initial')
            if fault == 'restart':
                executed['request_id'] = 'request-1'
            if fault == 'return':
                effects['returned_plan_digest'] = ''
            if fault == 'epoch':
                observed['epoch'] = '2'
        path = folder / f'row-{i}.json'
        path.write_text(json.dumps(effects))
        data['arrivals'].append(dict(arrival_id=name, budget_s=10., authorize_simulation=not (i == 2 and fault == 'preview'),
                                     effects=pointer(path)))
    path = folder / 'scenario.json'
    path.write_text(json.dumps(data))
    return path


@pytest.mark.parametrize('fault', [None, 'duplicate', 'stale', 'lost', 'payload', 'cargo', 'restart',
                                   'return', 'epoch', 'preview'])
def test_cli_three_boxes_or_latched_first_failure(tmp_path, fault):
    source = scenario(tmp_path, fault)
    output = tmp_path / 'run'
    result = subprocess.run([sys.executable, str(Path(__file__).with_name('packing_cell.py')),
        '--scenario', str(source), '--position-ranker', 'native', '--out', str(output)],
        capture_output=True, text=True, timeout=15)
    assert result.returncode == (2 if fault else 0), result.stderr + result.stdout
    report = json.loads((output / 'result.json').read_bytes())
    assert report['status'] == ('STOPPED' if fault else 'REPLAY_COMPLETE')
    assert report['ledger']['loaded_indices'] == ([1] if fault else [1, 2, 3])
    assert report['initial_map']['cargo'] == {'initial':'retained'}
    rows = [json.loads(s) for s in (output/'events.jsonl').read_text().splitlines()]
    assert not fault or all(row.get('data', {}).get('arrival_id') != 'arrival-3' for row in rows)
    if not fault:
        assert [row['data']['revision'] for row in rows if row['event'] == 'Prepared'] == [7, 8, 9]
        assert len({row['data']['request_id'] for row in rows if row['event'] == 'Executed'}) == 3


@pytest.mark.parametrize('failure', ['cancel', 'timeout'])
def test_cancel_or_timeout_during_prepare_has_zero_execution(failure):
    marker = []
    def prepare(arrival, current, request, deadline):
        marker.append(request)
        return {}
    ports = SimpleNamespace(prepare=prepare, cancelled=lambda:bool(marker) and failure == 'cancel')
    session = NewtonSequence(MapReceipt(**snapshot(0)), ports, lambda row:None,
                             clock=lambda:20. if marker and failure == 'timeout' else 1.)
    arrival = dict(arrival_id='a', budget_s=10., authorize_simulation=True)
    with pytest.raises((RuntimeError, TimeoutError)):
        session.step(arrival)
    assert session.state.phase is Phase.STOPPED
    with pytest.raises(RuntimeError):
        session.step(arrival)
    assert len(marker) == 1 and session.ledger.report()['loaded'] == 0


def test_control_session_requires_once_only_issued_identity(tmp_path):
    calls = []
    def execute(case):
        calls.append(case['plan_digest'])
        return dict(ok=True, holding=False)
    stream = ControlSession('one', SimpleNamespace(execute=execute))
    case = tmp_path / 'arm.json'
    case.write_text(json.dumps(dict(production_approved=True, certificate_id='cert', plan_digest='digest',
                                    identity=dict(request_id='request'))))
    command = dict(world='one', sequence=1, request_id='request', plan_digest='digest', op='execute',
                   case=str(case), case_sha256=pointer(case)['sha256'])
    reply = stream.handle(command)
    assert reply['sha256'] == pointer(tmp_path/'control.json')['sha256']
    with pytest.raises(ValueError, match='DUPLICATE_CONTROL_REQUEST'):
        stream.handle(dict(command, sequence=2))
    assert calls == ['digest'] and stream.stopped


def test_private_ros_prepare_refusal_never_dispatches(tmp_path, monkeypatch):
    """Real ROS service and CLI in a loopback-only domain. The synthetic owner refuses."""
    import threading
    import uuid
    import rclpy
    from luggage_description.container_geometry import descriptor_from_scene_config
    from luggage_description.scene_tf_config_utils import load_scene_tf_config
    from luggage_msgs.srv import PrepareJointOperationV2
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.serialization import serialize_message

    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', '108')
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros'))
    world = 'test_' + uuid.uuid4().hex
    path = scenario(tmp_path)
    spec = json.loads(path.read_bytes())
    geometry = descriptor_from_scene_config(load_scene_tf_config(spec['scene']['path'])).geometry_hash
    req = PrepareJointOperationV2.Request(expected_map_epoch='1', expected_map_revision=7, geometry_hash=geometry)
    request_path = tmp_path / 'request.cdr'
    request_path.write_bytes(serialize_message(req))
    spec.update(mode='newton', world=world, geometry_hash=geometry)
    spec['arrivals'][0]['prepare'] = pointer(request_path)
    path.write_text(json.dumps(spec))
    received = []

    def refuse(request, response):
        received.append(request.request_id)
        response.reason = 'CONTROLLED_REFUSAL'
        return response

    context = Context()
    rclpy.init(context=context, args=[])
    node = rclpy.create_node('joint_operation_prepare', namespace='/simulation/newton/' + world, context=context)
    node.declare_parameter('search_mode', 'batched')
    node.declare_parameter('position_ranker', 'native')
    node.declare_parameter('policy_weights', '')
    node.create_service(PrepareJointOperationV2, 'joint_operation/prepare', refuse)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin)
    thread.start()
    try:
        output = tmp_path / 'result'
        result = subprocess.run([sys.executable, str(Path(__file__).with_name('packing_cell.py')),
            '--scenario', str(path), '--out', str(output)], capture_output=True, text=True, timeout=15)
        assert result.returncode == 2 and 'PREPARE_REFUSED:CONTROLLED_REFUSAL' in result.stdout, result.stderr + result.stdout
        assert len(received) == 1 and not (output / 'newton.log').exists()
        assert json.loads((output / 'result.json').read_bytes())['completed'] == 0
    finally:
        executor.shutdown(timeout_sec=1.)
        thread.join(timeout=2.)
        node.destroy_node()
        context.try_shutdown()


def test_launch_keeps_only_private_prepare_and_check(tmp_path, monkeypatch):
    import runpy
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument, OpaqueFunction
    from launch_ros.utilities import evaluate_parameters, normalize_parameters

    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', '108')
    entry = Path(__file__).resolve().parents[2]/'src/luggage_planning/launch/newton_prepare.launch.py'
    launch = runpy.run_path(str(entry))
    launch['_prepare'].__globals__['Node'] = lambda **kwargs: kwargs
    context = LaunchContext()
    params = tmp_path / 'params.yaml'
    params.write_text('{}')
    context.launch_configurations.update(world='test', scene_tf_config='offline', prepare_parameters=str(params))
    for action in launch['generate_launch_description']().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
        if isinstance(action, OpaqueFunction):
            [owner] = action.execute(context)
    assert owner['executable'] == 'joint_operation_prepare_node.py'
    assert owner['namespace'] == '/simulation/newton/test'
    assert {name for _, name in owner['remappings']} == {
        '/simulation/newton/test/joint_operation/prepare', '/simulation/newton/test/joint_operation/check_prepared'}
    [values] = evaluate_parameters(context, normalize_parameters([owner['parameters'][-1]]))
    assert values['policy_weights'] == '' and values['position_ranker'] == 'native'
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '0')
    with pytest.raises(ValueError, match='ISOLATED_LOCAL'):
        launch['_prepare'](context)
