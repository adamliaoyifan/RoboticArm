"""Offline native control: an intermediate arm link must participate in collision checks.

Uses the frozen installed validator and the existing six-leg fixture. This is
scope qualification, not a claim about deployment geometry or live success.
"""
from dataclasses import replace
import hashlib
from pathlib import Path
import sys
import time

WORK = Path('/home/adamliao/.cache/elfin-capacity-20261125-g2')
sys.path.insert(0, str(WORK / 'src/luggage_planning/test'))
import test_snapshot_joint_path_native as connection_fixture
from test_joint_operation_certification_native import native_gate, operation

original_robot_fixture = connection_fixture.robot_fixture


def arm_collision_fixture():
    xml, srdf = original_robot_fixture()
    old = '<link name="arm3"/>'
    assert xml.count(old) == 1
    return xml.replace(old, '<link name="arm3"><collision><geometry>'
                       '<sphere radius="0.03"/></geometry></collision></link>'), srdf


connection_fixture.robot_fixture = arm_collision_fixture


def test_clear_six_leg_route_with_intermediate_arm_collision_body(native_gate):
    draft, candidate = operation(native_gate.model)
    result = native_gate.port.certify(draft, candidate,
        deadline=time.monotonic() + 5., cancelled=lambda: False)
    assert result.passed, result.reason


def test_intermediate_arm_obstacle_refuses_with_tool_and_payload_clear(native_gate):
    from geometry_msgs.msg import Pose
    from luggage_msgs.srv import ValidateRouteV2
    from moveit_msgs.msg import CollisionObject, PlanningScene
    from rclpy.serialization import deserialize_message, serialize_message
    from shape_msgs.msg import SolidPrimitive

    draft, candidate = operation(native_gate.model)
    retreat = deserialize_message(candidate.scenes.retreat.scene_cdr, PlanningScene)
    # Six 0.2m joint offsets put arm3 at x~=0.6 and the tool at x~=1.2.
    # The small q1 rotation during retreat stays inside this obstacle at arm3.
    obstacle = CollisionObject()
    obstacle.id = 'middle_arm_only'
    obstacle.header.frame_id = 'world'
    obstacle.operation = CollisionObject.ADD
    pose = Pose()
    pose.position.x = .6
    pose.orientation.w = 1.
    obstacle.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[.08]*3)]
    obstacle.primitive_poses = [pose]
    retreat.world.collision_objects.append(obstacle)
    raw = serialize_message(retreat)
    phase = replace(candidate.scenes.retreat, scene_cdr=raw,
                    scene_content_hash=hashlib.sha256(raw).hexdigest())
    candidate = replace(candidate, scenes=replace(candidate.scenes, retreat=phase))
    # Endpoint x extrema for this monotonic 0.05..0.06rad fixture interval;
    # payload half-width 0.1m and tool radius 0.03m both remain far away.
    for knot in draft.legs[-1].knots:
        tcp = native_gate.model.urdf.tcp(knot.positions, native_gate.model.path)
        assert tcp[0, 3] - .1 > .64
    assert draft.world_from_settled_box.translation[0] - .1 > .64
    result = native_gate.port.certify(draft, candidate,
        deadline=time.monotonic() + 5., cancelled=lambda: False)
    assert not result.passed
    response = deserialize_message(
        (native_gate.directory/native_gate.records[-1]['file']).read_bytes(), ValidateRouteV2.Response)
    assert all(leg.valid for leg in response.leg_results[:-1])
    assert response.leg_results[-1].edge_id == 'place_retreat'
    assert response.leg_results[-1].reason == 'COLLISION'
