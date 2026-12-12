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
        return dict(ok=True, holding=False, stopped=False)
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


def test_configured_wheel_survives_clean_path(tmp_path, monkeypatch):
    from packing_cell import newton_executable
    wheel = tmp_path/'packing-newton'
    wheel.write_text('#!/bin/sh\nexit 0\n')
    wheel.chmod(0o700)
    monkeypatch.setenv('PATH', '/usr/bin:/bin:/opt/ros/humble/bin')
    monkeypatch.setenv('PACKING_NEWTON_BIN', str(wheel))
    assert newton_executable() == str(wheel)
    for bad in ('', 'packing-newton', str(tmp_path), str(tmp_path/'missing')):
        monkeypatch.setenv('PACKING_NEWTON_BIN', bad)
        with pytest.raises(RuntimeError, match='INSTALL_REQUIRED'):
            newton_executable()


def test_checked_cdr_to_arm_preserves_issued_seal():
    from dataclasses import asdict, replace
    from luggage_description.container_geometry import descriptor_from_scene_config
    from luggage_description.scene_tf_config_utils import load_scene_tf_config
    from luggage_mapping.source import OperationMapSource, map_source_to_message
    from luggage_msgs.srv import PrepareJointOperationV2, CheckPreparedOperationV2
    from luggage_perception.frozen_suction_observation import FrozenObservationBinding
    from luggage_perception.frozen_suction_service import binding_to_message
    from luggage_planning.joint_operation.adapters import operation_plan_to_message
    from rclpy.serialization import serialize_message, deserialize_message
    from test_joint_operation_contracts import example_plan, seal_operation_plan
    from packing_arm_reference import freeze
    from packing_release import checked_plan

    scene = Path(get_package_share_directory('luggage_description'))/'config/scene_tf_deploy_update.yaml'
    geometry = descriptor_from_scene_config(load_scene_tf_config(str(scene))).geometry_hash
    draft = example_plan()
    identity = replace(draft.identity, geometry_hash=geometry)
    plan = seal_operation_plan(replace(draft, identity=identity))
    request = PrepareJointOperationV2.Request(request_id='req', observation_id='observation', generation=2,
        expected_map_epoch='1', expected_map_revision=7, expected_model_sha256='model', geometry_hash=geometry,
        robot_state_stamp_valid=True, robot_state_stamp_ns=15, start_joints=list(plan.start_joints))
    binding = FrozenObservationBinding('req', 'observation', 'retained', 'box', 2, 12, 'contact', 'a', 'b', 'c')
    source = OperationMapSource('scene', geometry, '1', 7, 5, 10, 'a'*64, 'ros', 1, 'b'*64)
    checked = CheckPreparedOperationV2.Response(current=True, map_source=map_source_to_message(source),
        frozen_observation=binding_to_message(binding))
    message = operation_plan_to_message(plan, identity, plan.plan_digest)
    def cdr(msg):
        return deserialize_message(serialize_message(msg), type(msg))
    approved, actual_source, actual_binding = checked_plan(cdr(request), cdr(message), cdr(checked), plan.plan_digest)
    assert (approved, actual_source, actual_binding) == (plan, source, binding)
    arm = freeze(dict(production_approved=True, plan=asdict(approved), certified_plan_digest=plan.plan_digest,
        preset_release=False, measured_attachment=asdict(approved.predicted_attachment),
        obstacles=[], allowed_contacts=[]), str(scene))
    assert arm['identity'] == asdict(identity) and arm['plan_digest'] == plan.plan_digest
    checked.frozen_observation.retention_id = 'swapped'
    with pytest.raises(ValueError, match='binding digest mismatch'):
        checked_plan(request, message, checked, plan.plan_digest)
    checked.frozen_observation = binding_to_message(binding)
    request.generation += 1
    with pytest.raises(ValueError, match='IDENTITY'):
        checked_plan(request, message, checked, plan.plan_digest)


def measured_release(name='flat'):
    from dataclasses import replace
    from moveit_msgs.msg import PlanningScene
    from luggage_planning.placement_prior.cargo_scene import collision_object
    from luggage_planning.placement_prior.contracts import Transform
    from luggage_planning.planning_contract.attachment_geometry import freeze_geometry
    from packing_case_export import synthetic_snapshot
    from packing_release import retained
    from test_joint_operation_contracts import example_plan

    captured = synthetic_snapshot(name)
    original = replace(captured.source, map_revision=6, observed_revision=8, last_integrated_stamp_ns=10**9)
    draft = example_plan()
    attachment = freeze_geometry((.30, .30, .20), (0., 0., .1), (1., 0., 0., 0.),
                                 draft.predicted_attachment.conservative.limits)
    container = Transform((0., 0., 0.), (0., 0., 0., 1.))
    # T fixture occupies 16 x 16 cells up to its measured top at 0.73 m.
    target = Transform((0., 0., .63), (0., 0., 0., 1.))
    plan = replace(draft, plan_digest='f'*64, world_from_settled_box=target, predicted_attachment=attachment,
                   identity=replace(draft.identity, request_id=name, scene_revision=original.scene_revision,
                                    map_revision=original.map_revision, geometry_hash=original.geometry_hash))
    item = retained(plan, container)
    scene = PlanningScene()
    scene.world.collision_objects = [collision_object(item.transformed('world', container.translation,
                                                                     container.quaternion_xyzw))]
    captured = replace(captured, volume=replace(captured.volume, cargo_geometry_json=(item.state_json(),)))
    return captured, scene, plan, original, container


def test_measured_release_requires_real_top_cargo_and_bound_clock():
    from packing_release import release_stamp, verify_release
    captured, scene, plan, original, container = measured_release()
    control = dict(plan_digest=plan.plan_digest, holding=False, clock_s=2.,
        events=[dict(t_s=.5, event='attached'), dict(t_s=1., event='released')],
        feedback=[dict(t_s=1., phase='retreat', holding=False)])
    stamp = release_stamp(control, plan, original, 10**9)
    assert stamp == 2*10**9
    with pytest.raises(ValueError, match='UNBOUND_RELEASE'):
        release_stamp(dict(control, plan_digest='wrong'), plan, original, 10**9)
    record = {}
    receipt, published, _ = verify_release(captured, scene, plan, original, container, stamp+10**9,
                                           record.__setitem__)
    assert receipt.cargo == published and len(published) == 1 and record['coverage']['accepted']
    with pytest.raises(ValueError, match='STALE_RELEASE'):
        verify_release(captured, scene, plan, original, container, 13*10**9, record.__setitem__)
    with pytest.raises(ValueError, match='TOP_NOT_OBSERVED'):
        verify_release(*measured_release('free'), stamp+10**9, record.__setitem__)
    scene.world.collision_objects.clear()
    with pytest.raises(ValueError, match='PUBLICATION_INCOMPLETE'):
        verify_release(captured, scene, plan, original, container, stamp+10**9, record.__setitem__)


def test_return_requires_fresh_native_verdict_and_endpoints(tmp_path):
    import time
    from luggage_msgs.srv import ValidateRouteV2
    from luggage_msgs.msg import RouteLegResultV2
    from packing_cell import pinned
    from packing_release import verify_release
    from packing_return import certify_return

    captured, scene, plan, original, container = measured_release()
    _, _, snapshot = verify_release(captured, scene, plan, original, container, 3*10**9, lambda *_: None)
    current = []
    observer = SimpleNamespace(snapshot=snapshot, captured=captured, route=object(), scales=(.2, .1),
                               require_current=lambda deadline:current.append(True))
    start = plan.legs[-1].knots[-1].positions
    target = plan.start_joints
    path = tmp_path/'pinned.json'
    path.write_text(json.dumps(dict(joint_names=plan.legs[-1].joint_names,
        knots=[dict(positions=q, velocities=[0.]*6, accelerations=[0.]*6, effort=[], time_from_start_ns=t)
               for q, t in ((start, 0), (target, 4*10**9))])))
    arrival = dict(return_trajectory=pointer(path))
    ports = SimpleNamespace(folder=tmp_path, observer=observer, arrival=arrival, world='unit',
                            scenario=dict(pickup_joints_rad=target))
    result = dict(feedback=[dict(measured_rad=start)], control_sha256='a'*64)
    def run():
        return certify_return(ports, plan, result, time.monotonic()+30., pinned)
    with pytest.raises(ValueError, match='AUTHORIZATION'):
        run()
    arrival['authorize_return'] = True
    result['feedback'][-1]['measured_rad'] = [1.]*6
    with pytest.raises(ValueError, match='INVALID_EMPTY_RETURN'):
        run()
    result['feedback'][-1]['measured_rad'] = start
    def service(client, request, deadline):
        assert client is observer.route and len(request.load_state_scenes) == 1
        [leg] = request.legs
        assert leg.edge_id == 'return' and not leg.carrying and not leg.support_payload_id
        n = leg.n_samples
        verdict = RouteLegResultV2(edge_id=leg.edge_id, valid=True, first_invalid_sample=n, n_samples=n,
                                    min_distance_m=[.1]*n)
        return ValidateRouteV2.Response(all_valid=True, request_id=request.request_id, model_sha256='model',
            scene_digest=request.scene_digest, route_digest=request.route_digest, leg_results=[verdict])
    def wrong(client, request, deadline):
        response = service(client, request, deadline)
        response.scene_digest = 'swapped'
        return response
    ports._call = wrong
    with pytest.raises(ValueError, match='CERTIFICATION_IDENTITY'):
        run()
    assert not current
    ports._call = service
    route = run()
    assert current == [True] and route['sample_times_ns'][-1] == 4*10**9
    assert route['certificate_sha256'] == pointer(tmp_path/'return_response.cdr')['sha256']


def test_changed_return_certificate_stops_before_replay(tmp_path):
    session = ControlSession('session', SimpleNamespace(
        execute=lambda case: dict(ok=True, holding=False, stopped=False)))
    path = tmp_path / 'arm.json'
    path.write_text(json.dumps(dict(production_approved=True, certificate_id='issuer',
        plan_digest='sealed', identity=dict(request_id='request', model_sha256='model'))))
    command = dict(world='session', sequence=1, request_id='request', plan_digest='sealed', op='execute',
                   case=str(path), case_sha256=pointer(path)['sha256'])
    reply = session.handle(command)
    cert = tmp_path / 'return_response.cdr'
    cert.write_bytes(b'original')
    route = tmp_path / 'return.json'
    route.write_text(json.dumps(dict(control_sha256=reply['sha256'], world='session', request_id='request',
        model_sha256='model', plan_digest='sealed', route_digest='frozen', scene_digest='verified',
        certificate_sha256=pointer(cert)['sha256'])))
    cert.write_bytes(b'replaced')
    with pytest.raises(ValueError, match='UNCERTIFIED_OR_STALE_RETURN'):
        session.handle(dict(command, op='return', sequence=2, case=str(route), case_sha256=pointer(route)['sha256']))
    assert session.stopped and not (tmp_path/'return_control.json').exists()
