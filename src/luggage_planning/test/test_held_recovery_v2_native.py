"""Installed Humble V2 action, KDL/OMPL, timed certification and synthetic S20 grants."""
from dataclasses import replace
import gc
import hashlib
import json
import os
import threading
import time
from types import SimpleNamespace as NS

import pytest
import rclpy
from luggage_msgs.action import RecoverHeldPayloadV2
from luggage_msgs.msg import ExecutorStopStateV1, VacuumIoV2
from luggage_msgs.srv import AuthorizeHardwareLegV1 as Auth, RemovePickupBoxV1, VacuumCommandV2
from moveit_msgs.msg import PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.serialization import deserialize_message, serialize_message

from luggage_planning.joint_operation.certification import _wire_leg
from luggage_planning.joint_operation.held_recovery_v2 import HeldRecoveryV2Execution
from luggage_planning.joint_operation.motion import StrictOperationMotionPort
from luggage_planning.joint_operation.planner import JointOperationPlanner
from luggage_planning.joint_operation.recovery_clearance import UNAVAILABLE
from luggage_planning.joint_operation.runtime import OperationJournal
from luggage_planning.joint_operation.runtime_ports import OperationRuntimePorts, OperationRpc
from luggage_planning.joint_operation.scenes import _box
from luggage_planning.motion.motion_ownership import MotionOwnership
from luggage_planning.placement_prior.contracts import Transform
from test_held_recovery_v2 import Area, measured, retain
from test_joint_operation_endpoints_native import native_stack, candidate_for
from test_joint_operation_motion_native import controller
from test_joint_operation_runtime import map_inputs
from test_payload_loss_motion_native import until

pytestmark = pytest.mark.skipif(not os.environ.get('JOINT_NATIVE_ENDPOINT_EXECUTABLE'),
                                reason='requires installed recovery services')


@pytest.fixture(scope='module')
def native_gate(native_stack):
    return native_stack


def call(future):
    until(future.done, timeout=35.)
    return future.result()


@pytest.fixture
def cell(native_stack, controller, request):
    stack, c = native_stack, controller
    identity, start, candidate = candidate_for(stack.model)
    identity = replace(identity, generation=1, observation_stamp_ns=time.time_ns()-500_000_000)
    original = JointOperationPlanner(stack.endpoints, stack.connections, stack.certifier,
        velocity_scale=.2, acceleration_scale=.1, certification_reserve_s=2.5,
        max_branch_attempts=4).prepare(identity, start, (candidate,), budget_s=20.)
    assert original.status == 'PLAN_READY', original.trace
    plan = original.plan
    scene = deserialize_message(candidate.scenes.carry.scene_cdr, PlanningScene)
    x, y, z = plan.world_from_pick_box.translation
    scene.world.collision_objects.append(_box('pickup_platform', (.4, .35, .03),
        Transform((x, y, z-.065), (0., 0., 0., 1.)), 'world'))
    state = NS(sequence=0, high=True, grants=[], releases=[], checks=[], revisions=[],
               scenario=request.node.callspec.params['scenario'], scene=scene, removals=[])
    node = rclpy.create_node('held_recovery_fixture_' + str(time.monotonic_ns()), context=stack.node.context)
    node._group = ReentrantCallbackGroup()
    node.declare_parameter('velocity_scale', .2)
    node.declare_parameter('acceleration_scale', .1)
    owner = MotionOwnership()
    directory = stack.directory/request.node.name
    directory.mkdir(exist_ok=False)
    area = Area(time.time_ns)

    def record(name, value):
        if name == 'view_certification_request':
            state.checks.append(value.legs[0].edge_id)
            assert min(value.joint_velocity_limits) > 0 and min(value.joint_acceleration_limits) > 0
        if (name == 'recovery_stage.json' and state.scenario == 'lower'
                and json.loads(value)['stage'] == 'RECOVERY_DISPATCH_1'):
            area.status = 'OCCUPIED'
        if name == 'recovery_confirm_release_request' and state.scenario == 'release':
            area.status = 'OCCUPIED'
        c.record(name, value if isinstance(value, bytes) else serialize_message(value))

    motion = StrictOperationMotionPort(node, motion_lock=owner.motion_lock, start_tolerance_rad=.01,
        end_tolerance_rad=.01, max_joint_age_ns=10**9, recorder=record)
    io = node.create_publisher(VacuumIoV2, '/vacuum/io_v2', 10)
    stopped = node.create_publisher(ExecutorStopStateV1, '/trajectory_executor/stop_state_v1',
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def sample():
        state.sequence += 1
        io.publish(VacuumIoV2(stamp=node.get_clock().now().to_msg(), source_instance='fixture',
            sequence=state.sequence, valid=True, di0=int(state.high), do0=int(state.high)))

    def grant(req, reply):
        reply.accepted, reply.authorization_id, reply.controller_session = True, req.authorization_id, 'fixture'
        reply.profile_digest, reply.backend, reply.goal_id = 'a'*64, 'waypoint', 'synthetic-fjt'
        reply.velocity_deg_s, reply.acceleration_deg_s2 = 18., 20.
        if req.command == req.AUTHORIZE:
            state.grants.append(req)
        elif req.command == req.STOP:
            stopped.publish(ExecutorStopStateV1(stamp=node.get_clock().now().to_msg(),
                source_instance='fixture', goal_id=reply.goal_id, request_sequence=1, stop_return_code=0,
                robot_state_valid=True, standstill_confirmed=True, stop_confirmed=state.scenario != 'stop'))
        elif req.command == req.STATUS:
            reply.succeeded = True
        return reply

    def release(req, reply):
        assert not req.enable and state.checks[-1] == 'return_retreat'
        assert len(state.grants) == 3 and not owner.motion_lock.locked()
        state.releases.append(req)
        state.high = False
        reply.success = True
        return reply

    def apply(req, reply):
        assert not state.high
        if state.removals:
            obj, = req.scene.world.collision_objects
            assert obj.id == 'pickup_box' and obj.operation == obj.REMOVE
            state.scene.world.collision_objects = [item for item in state.scene.world.collision_objects
                                                   if item.id != obj.id]
        else:
            state.scene.robot_state.attached_collision_objects = []
            state.scene.world.collision_objects.extend(req.scene.world.collision_objects)
            state.scene.allowed_collision_matrix = req.scene.allowed_collision_matrix
        reply.success = True
        return reply

    def remove(req, reply):
        assert len(state.grants) == 4 and not state.high
        assert any(obj.id == 'pickup_box' for obj in state.scene.world.collision_objects)
        state.removals.append(req)
        reply.arrival_id, reply.removed_box_id = req.arrival_id, req.expected_box_id
        reply.success, reply.pickup_clear_confirmed, reply.receipt_id = True, True, 'removed'
        return reply

    if state.scenario == 'skip':
        node.create_service(RemovePickupBoxV1, '/loading_cell/remove_pickup_box', remove)

    # The physical IO source runs independently of the planner executor.
    done = threading.Event()
    def stream():
        while not done.wait(.01):
            sample()
    publisher = threading.Thread(target=stream, daemon=True)
    node.create_service(Auth, '/trajectory_executor/authorize_hardware_leg_v1', grant)
    node.create_service(VacuumCommandV2, '/vacuum/command_v2', release)
    node.create_service(ApplyPlanningScene, '/apply_planning_scene', apply)
    base = OperationRuntimePorts.__new__(OperationRuntimePorts)
    base.apply_client = node.create_client(ApplyPlanningScene, '/apply_planning_scene')
    base.vacuum_client = node.create_client(VacuumCommandV2, '/vacuum/command_v2')
    base.apply_type, base.vacuum_type = ApplyPlanningScene, VacuumCommandV2
    base.rpc = OperationRpc(record)
    base.plan, base.node, base.model = plan, node, stack.model
    base.observation = NS(domain=NS(instance_id='arrival'))
    base.revision, base.pickup_id, base.geometry = 'scene', 'pickup_box', plan.predicted_attachment
    base.watchdog, base.hardware = motion.watchdog, motion.hardware
    base.controller_terminal = lambda: not owner.motion_lock.locked()
    base.released = base.recovery_release = False
    base.vertical_policy = base.vertical = None
    base.native = NS(velocity_limits=(.314,)*6, acceleration_limits=(.314,)*6, max_samples=50000,
                     unresolved=lambda: False)
    base.static_world = NS(box_vertices={'pickup_platform': ()})
    base.joints = c.sample
    base.map_port, base.map_age_limit_ms = NS(), 1000
    base.scene = lambda **kwargs: state.scene
    base.require_recovery_calibration = lambda: None
    base.original_source, updated, _, _ = map_inputs()
    base.pipeline, base.record = NS(reuse=False), record

    def lifecycle(*, scene_revision, expected_epoch, deadline, require_fresh):
        assert require_fresh and expected_epoch == updated.epoch and scene_revision == updated.scene_revision
        return updated

    base.map_port.check_source_lifecycle = lifecycle

    def capture(*, require_latest):
        assert require_latest
        raw = serialize_message(state.scene)
        base._last_scene = deserialize_message(raw, PlanningScene)
        base.last_map = NS(source=updated, surface=NS(record_json=b'captured surface'))
        base.snapshot = replace(candidate.scenes.carry, map_revision=8, scene_cdr=raw,
                                scene_content_hash=hashlib.sha256(raw).hexdigest())
        state.revisions.append(base.snapshot.map_revision)

    base.capture = capture
    p = NS(node=node, ports=base, motion=motion, owner=owner, handle=object(),
        _active=threading.Lock(), _restored_unresolved=False, _uncertain=False,
        journal=OperationJournal(directory/'journal.json', capacity=8), evidence_root=directory,
        watchdog=motion.watchdog, interlocked=motion.watchdog.check, pending_motion_command=None,
        skip_box=NS(owns_session=False, feeder_type=RemovePickupBoxV1,
            feeder=node.create_client(RemovePickupBoxV1, '/loading_cell/remove_pickup_box')),
        pickup_view=NS(owns_session=False), record=record)
    goal = retain(p, plan)
    if state.scenario == 'stop':
        goal.recovery_budget_s = .5
    p.held_recovery = HeldRecoveryV2Execution(p, area)
    client = ActionClient(stack.node, RecoverHeldPayloadV2, '/joint_operation/recover_held_payload_v2')
    executor = rclpy.executors.MultiThreadedExecutor(num_threads=5, context=node.context)
    executor.add_node(node)
    worker = threading.Thread(target=executor.spin, daemon=True)
    gc.collect()
    worker.start()
    publisher.start()
    try:
        until(client.server_is_ready)
        if state.scenario == 'skip':
            until(p.skip_box.feeder.service_is_ready)
        until(motion.client.server_is_ready)
        until(base.hardware.client.service_is_ready)
        until(lambda: motion.watchdog.reading('').count >= 8)
        motion.watchdog.arm(identity.request_id, 'pick_lift', 'fixture')
        base.provider, base.actual, base.physical_hold = measured(
            plan, motion.watchdog.reading(identity.request_id), time.time_ns())
        # Model the successful pick lift immediately before business timeout.
        deadline = time.monotonic()+3.
        base.hardware.freeze(deadline)
        leg = plan.legs[2]
        ticket = base.hardware.prepare(_wire_leg(leg).knots, identity.request_id, plan.plan_digest,
            2, leg.name, (base.native.velocity_limits, base.native.acceleration_limits), deadline)
        base.hardware.authorize(ticket, deadline)
        c.state.results.append('success')
        c.update(leg.knots[-1].positions)
        before = len(c.state.goals)
        def run():
            handle = call(client.send_goal_async(goal))
            assert handle.accepted
            return call(handle.get_result_async()).result
        yield state, p, run, lambda: c.state.goals[before:]
    finally:
        done.set()
        publisher.join(timeout=1.)
        record('recovery_io.json', json.dumps(dict(
            fault=vars(motion.watchdog.fault) if motion.watchdog.fault else None,
            history=[vars(row) for row in motion.watchdog.history()])).encode())
        client.destroy()
        executor.shutdown(timeout_sec=3.)
        worker.join(3.)
        p.held_recovery.server.destroy()
        motion.client.destroy()
        node.destroy_node()
        assert not worker.is_alive() and not owner.motion_lock.locked()


@pytest.mark.parametrize('scenario', ['skip', 'missing_feeder', 'lower', 'release', 'stop'])
def test_installed_action_new_map_and_lower_gate(cell, scenario):
    from elfin_trajectory_executor.hardware_authorization import trajectory_digest
    state, parent, run, sent = cell
    result = run()
    if scenario == 'stop':
        assert not result.motion_terminal and result.retained_responsibility
        assert not sent() and len(state.grants) == 1 and not state.checks and not state.releases
        assert 'STOP_UNCONFIRMED' in result.reason
        return
    assert result.success == (scenario == 'skip') and result.motion_terminal, result.reason
    assert result.retained_responsibility != result.success
    assert parent.machine.plan.identity.map_revision == 7 and set(state.revisions) == {8}
    assert state.checks[:3] == ['return_carry', 'return_lower', 'return_retreat'], result.reason
    count = {'lower': 1, 'release': 2, 'missing_feeder': 3, 'skip': 3}[scenario]
    names = ['return_carry', 'return_lower', 'return_retreat'][:count]
    assert [req.leg_name for req in state.grants[1:]] == names, result.reason
    assert len(sent()) == len(names)
    for grant, wire in zip(state.grants[1:], sent()):
        assert grant.trajectory_digest == trajectory_digest(wire.trajectory.joint_trajectory)
        assert grant.request_id == 'return-1' and grant.plan_digest != parent.machine.plan.plan_digest
    if scenario in ('lower', 'release'):
        assert result.reason == UNAVAILABLE and not state.releases and state.high
    else:
        assert result.disposition == ('SKIPPED' if result.success else 'RETURNED_AWAITING_REMOVAL')
        assert result.empty_confirmed and result.pickup_clear_confirmed == result.success
        assert state.checks[3:] == ['return_carry', 'return_lower', 'return_retreat', 'return_retreat']
        assert len(state.releases) == 1 and not state.high
        assert any(obj.id == 'pickup_box' for obj in state.scene.world.collision_objects) != result.success
    assert run() == result and len(sent()) == len(names)
    assert len(state.removals) == int(result.success)
    assert (parent.owner.snapshot()['active'] is None) == result.success
