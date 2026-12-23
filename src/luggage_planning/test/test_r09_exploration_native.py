"""P1.5 R09 carry_lidar_0 through the exploration gate and the compiled S20 validator."""
from hashlib import sha256
from itertools import combinations, product
import json
import os
from pathlib import Path
import signal
import subprocess
import time
from types import SimpleNamespace
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix
from luggage_msgs.srv import ValidateRouteV2
from moveit_msgs.msg import PlanningScene
import pytest
import rclpy
from rclpy.serialization import serialize_message
import yaml

from luggage_planning.joint_operation.contracts import JointKnot, OperationLeg, OPERATION_JOINTS
from luggage_planning.joint_operation.motion import MotionOutcome
from luggage_planning.joint_operation.post_place_explore import PostPlaceExplorer
from luggage_planning.joint_operation.tool_arm_acm_policy import (
    MOVING_ARM_COLLISION_LINKS, TOOL_COLLISION_LINKS, validate_tool_arm_acm)
from luggage_planning.motion.planning_scene_client import acm_pair_allowed, set_acm_pair
from test_support_parameters import model as s20_model


# 01099_observation_motion_goal through the end of the colliding interval.
# Both intervals have zero velocity and acceleration at each knot.
R09 = (
    (0, (4.93831729888916, -2.635472297668457, -0.4540455639362335,
         4.658903121948242, 1.564669132232666, 1.7967243194580078)),
    (24437009126, (4.465662798076525, -2.6604829519193154, 0.22856872403335737,
                   0.5665227527405108, -1.2014272006367417, 0.37743798608306744)),
    (85659958936, (-5.787130277311669, -1.622887740345811, 2.685866396323052,
                   -1.8972374890064012, 2.4061606725829803, 4.994488564883658)),
)


def unloaded_scene(semantic):
    """Isolate robot self-collision with the installed SRDF's full robot ACM."""
    scene = PlanningScene(robot_model_name='S20')
    scene.robot_state.joint_state.name = list(OPERATION_JOINTS)
    scene.robot_state.joint_state.position = list(R09[0][1])
    acm = scene.allowed_collision_matrix
    for pair in ET.fromstring(semantic).findall('disable_collisions'):
        set_acm_pair(acm, pair.get('link1'), pair.get('link2'), True)
    fixed = list(combinations(TOOL_COLLISION_LINKS, 2))
    fixed.extend(product(TOOL_COLLISION_LINKS, ('elfin_link6', 'elfin_end_link')))
    assert len(fixed) == 14 and all(acm_pair_allowed(acm, *pair) for pair in fixed)
    checked = list(product(TOOL_COLLISION_LINKS, MOVING_ARM_COLLISION_LINKS))
    assert len(checked) == 24 and not any(acm_pair_allowed(acm, *pair) for pair in checked)
    validate_tool_arm_acm(acm)
    return serialize_message(scene)


@pytest.fixture
def validator(s20_model, tmp_path, monkeypatch):
    """Run the package executable in normal pytest/CTest, on a private service name."""
    prefix = Path(get_package_prefix('luggage_planning'))
    binary = prefix / 'lib/luggage_planning/validate_route_node'
    xml = s20_model['robot_description']
    srdf = s20_model['robot_description_semantic']
    params = tmp_path / 's20.yaml'
    params.write_text(yaml.safe_dump({'validate_route_v2': {'ros__parameters': dict(
        robot_description=xml, robot_description_semantic=srdf, use_sim_time=True)}}))
    name = f'/r09_{os.getpid()}/validate_route_v2'
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    context = rclpy.context.Context()
    rclpy.init(args=[], context=context)
    node = rclpy.create_node('r09_replay', context=context)
    client = node.create_client(ValidateRouteV2, name)
    executor = rclpy.executors.SingleThreadedExecutor(context=context)
    executor.add_node(node)
    process = subprocess.Popen([str(binary), '--ros-args', '--params-file', str(params),
                                '-r', '/validate_route_v2:=' + name])
    try:
        assert client.wait_for_service(timeout_sec=10.) and process.poll() is None
        yield client, executor, sha256((xml + srdf).encode()).hexdigest(), unloaded_scene(srdf)
    finally:
        executor.shutdown()
        node.destroy_node()
        context.shutdown()
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
        try:
            assert process.wait(timeout=5.) == 0
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
            raise


def test_r09_shallow_self_contact_stops_exploration_before_dispatch(validator):
    client, executor, model_hash, scene_cdr = validator
    calls, refusals, submissions = [], [], []

    def call(client, request, deadline, label):
        future = client.call_async(request)
        executor.spin_until_future_complete(future, timeout_sec=30.)
        assert future.done()
        calls.append((request, future.result()))
        return future.result()

    def submit(leg, **kwargs):
        submissions.append(leg)
        return MotionOutcome(True, True, True, 'test')

    explorer = object.__new__(PostPlaceExplorer)
    explorer.ports = SimpleNamespace(
        snapshot=SimpleNamespace(scene_cdr=scene_cdr), released=True, revision='R09',
        model=SimpleNamespace(model_sha256=model_hash), rpc=SimpleNamespace(call=call),
        native=SimpleNamespace(service=ValidateRouteV2, client=client, max_samples=50000,
                               velocity_limits=(.314,) * 6, acceleration_limits=(.314,) * 6),
        deadline=time.monotonic() + 60., cancelled=lambda: False, joints=None)
    explorer.record = lambda key, raw: refusals.append(json.loads(raw))
    explorer.refresh_attempts = 1
    explorer.postprocessor = None
    explorer.motion = SimpleNamespace(exploration_guard=None, execute_observation=submit)

    def view(rows):
        knots = tuple(JointKnot(q, (0.,) * 6, (0.,) * 6, (), t) for t, q in rows)
        return OperationLeg('post_place_explore', 'retreat', 'carry_lidar_0', 'R09',
                            1036780000000, OPERATION_JOINTS, knots)

    assert not explorer.move(view(R09))
    assert not submissions
    (request, response), = calls
    assert response.result == 0 and not response.all_valid
    failure, = response.leg_results
    assert failure.reason == 'COLLISION' and failure.first_invalid_sample == 6771
    hit = failure.contacts[0]
    assert {hit.body_1, hit.body_2} == {'elfin_link3', 'mid360_mount_frame'}
    assert hit.body_type_1 == hit.body_type_2 == 0
    assert 0 < hit.depth < .001
    assert hit.depth == pytest.approx(.00003082448963, abs=1e-8)
    assert refusals[0]['reason'] == 'EXPLORATION_CLEARANCE_REFUSED'
    assert refusals[0]['minimum_m'] == -hit.depth

    # Bracket all 73 colliding samples and retime to rest. The short sweep
    # passes winding limits, so those limits alone cannot hide a policy error.
    def sweep(j5_offset):
        rows = []
        for t, index in [(0, 6760), (1868608143, 6850)]:
            q = list(request.legs[0].sample_positions_flat[6 * index:6 * index + 6])
            q[4] += j5_offset
            rows.append((t, q))
        return view(rows)

    assert not explorer.move(sweep(0.))
    assert not submissions and calls[-1][1].leg_results[0].reason == 'COLLISION'
    clear = sweep(-.03)
    assert explorer.move(clear)
    assert submissions == [clear]
    _, passed = calls[-1]
    assert passed.all_valid and not passed.leg_results[0].contacts
    assert passed.leg_results[0].first_invalid_sample == 188
