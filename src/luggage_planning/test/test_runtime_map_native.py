"""Prepare -> actual runtime map/scene/contact -> native suffix certification.

Synthetic measured robot and owner inputs. Scene transport is real ROS; there
is no actuator, vacuum effect, simulator, physical placement or sensor accuracy
qualification. Both backends run in separate processes/evidence directories.
"""
import copy
import json
import os
from pathlib import Path
import time
import threading
from types import SimpleNamespace

import pytest

from test_joint_operation_endpoints_native import native_stack
from test_joint_operation_preparation_native import prepare_stack
from test_joint_operation_observer_native import observer_owner

pytestmark = [pytest.mark.skipif(not os.environ.get('JOINT_NATIVE_ENDPOINT_EXECUTABLE'),
    reason='explicit native runtime map gate'),
    pytest.mark.parametrize('prepare_stack', [os.environ.get('JOINT_MAP_BACKEND', 'observer')], indirect=True)]


@pytest.fixture(params=['reference', 'deduplicated', 'prefetched'])
def runtime_ports(prepare_stack, request):
    from rclpy.serialization import serialize_message
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.parameter import Parameter
    from moveit_msgs.msg import CollisionObject
    from moveit_msgs.srv import ApplyPlanningScene
    from luggage_msgs.action import ExecuteJointOperationV2
    from luggage_perception.ros_suction_domain import domain_to_message
    from luggage_planning.joint_operation.motion import MeasuredJointSample
    from luggage_planning.joint_operation.runtime_ports import OperationRuntimePorts

    f = prepare_stack
    directory = f.directory/request.node.name
    directory.mkdir()
    records = []
    capture_lock = threading.RLock()
    def record(name, message):
        raw = message if isinstance(message, bytes) else serialize_message(message)
        with capture_lock:
            file = '%04d_' % len(records)+name+'.cdr'
            (directory/file).write_bytes(raw)
            records.append(file)
    original = copy.deepcopy(f.state.scene)
    effects = []
    def apply_scene(query, response):
        record('scene_apply_request', query)
        effects.append('owned_scene')
        scene, diff = f.state.scene, query.scene
        for obj in diff.world.collision_objects:
            scene.world.collision_objects = [old for old in scene.world.collision_objects if old.id != obj.id]
            if obj.operation != CollisionObject.REMOVE:
                scene.world.collision_objects.append(copy.deepcopy(obj))
        scene.robot_state.attached_collision_objects = copy.deepcopy(diff.robot_state.attached_collision_objects)
        if diff.allowed_collision_matrix.entry_names:
            scene.allowed_collision_matrix = copy.deepcopy(diff.allowed_collision_matrix)
        response.success = True
        record('scene_apply_response', response)
        return response
    service = f.owner.create_service(ApplyPlanningScene, '/apply_planning_scene', apply_scene,
        callback_group=ReentrantCallbackGroup())
    ports = None
    failure = None
    try:
        query = copy.deepcopy(f.request)
        query.request_id = 'runtime-'+request.node.name
        for slot in query.slots:
            slot.identity.request_id = query.request_id
        prepared = f.call(query)
        record('prepare_input', query)
        record('prepare_output', prepared)
        assert prepared.success, prepared.reason
        # Real runtime composition for all modes; preparation remains the
        # fixture's frozen policy. This is wiring/admission, not a speed gate.
        if not f.root.has_parameter('pipeline_mode'):
            f.root.declare_parameter('pipeline_mode', request.param)
        else:
            f.root.set_parameters([Parameter('pipeline_mode', value=request.param)])
        ports = OperationRuntimePorts(f.root, record=record)
        for client in (ports.check_client, ports.apply_client, ports.scene_client, ports.native.client):
            assert client.wait_for_service(timeout_sec=5.)
        ports.joints = lambda: MeasuredJointSample(tuple(map(float, query.start_joints)), query.robot_state_stamp_ns, True)
        goal = ExecuteJointOperationV2.Goal(plan=prepared.plan, detection=query.detection,
            top_domain=domain_to_message(f.domain), budget_s=20.)
        record('runtime_goal', goal)
        yield SimpleNamespace(f=f, ports=ports, goal=goal, directory=directory,
            record=record, effects=effects)
    except BaseException as error:
        import traceback
        failure = dict(type=type(error).__name__, reason=str(error), traceback=traceback.format_exc())
        raise
    finally:
        if ports is not None:
            ports.map_port._await_releases(time.monotonic()+3.)
        f.state.scene = original
        f.owner.destroy_service(service)
        (directory/'manifest.json').write_text(json.dumps(dict(capture_complete=True,
            replay_possible=True, records=records, effects=effects, failure=failure,
            map_backend=f.root.map_backend,
            scope='real Prepare/runtime/contact/map/native certification; no motion/vacuum/physics'), indent=2))


def test_issued_plan_enters_selected_map_runtime_and_native_suffix(runtime_ports):
    s = runtime_ports
    plan = s.ports.open(s.goal, deadline=time.monotonic()+20., cancelled=lambda: False)
    assert plan.plan_digest == s.goal.plan.plan_digest
    assert s.ports.original_source.producer == s.f.root.map_backend
    original = s.ports.original_source
    checked = s.ports.validate(0)
    assert checked.receipt.accepted, checked.receipt.reason
    assert checked.native_validation_id
    assert s.ports.original_source == original
    assert s.ports.last_map.source.producer == s.f.root.map_backend
    assert s.effects == ['owned_scene']


def test_new_scene_obstacle_refuses_native_suffix_without_motion(runtime_ports):
    from luggage_planning.joint_operation.scenes import _box
    from luggage_planning.placement_prior.contracts import Transform
    s = runtime_ports
    s.ports.open(s.goal, deadline=time.monotonic()+20., cancelled=lambda: False)
    tcp = s.ports.model.urdf.tcp(tuple(s.goal.plan.legs[0].trajectory.trajectory.points[0].positions), s.ports.model.path)
    s.f.state.scene.world.collision_objects.append(_box('runtime_new_blocker', (.2,)*3,
        Transform(tuple(tcp[:3, 3]), (0., 0., 0., 1.)), 'world'))
    checked = s.ports.validate(0)
    assert not checked.receipt.accepted
    assert not checked.native_validation_id
    from rclpy.serialization import deserialize_message
    from luggage_msgs.srv import ValidateRouteV2
    responses = [deserialize_message(path.read_bytes(), ValidateRouteV2.Response)
        for path in s.directory.glob('*_response.cdr') if path.name.split('_', 1)[1] == 'response.cdr']
    assert responses, 'must reach actual native certifier, not an earlier admission refusal'
    assert any(not leg.valid and leg.reason == 'COLLISION'
        and any('runtime_new_blocker' in (c.body_1, c.body_2) for c in leg.contacts)
        for reply in responses for leg in reply.leg_results)
    assert s.effects == ['owned_scene']


def test_wrong_backend_source_refuses_before_scene_effect(runtime_ports):
    s = runtime_ports
    s.ports.map_backend = 'observer' if s.f.root.map_backend == 'grid_g' else 'grid_g'
    with pytest.raises(ValueError, match='OPERATION_MAP_BACKEND_MISMATCH'):
        s.ports.open(s.goal, deadline=time.monotonic()+20., cancelled=lambda: False)
    assert not s.effects
