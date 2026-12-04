"""Installed native phase and partial-witness controls; no Gazebo or motion."""
import json
import os
from pathlib import Path
import subprocess
import threading
import time

import pytest
from rclpy.serialization import deserialize_message, serialize_message
from luggage_msgs.srv import CheckGraspLocalPaths, CheckOperationLocalPhaseV1

from luggage_planning.joint_operation.phase_endpoints import (
    NativeOperationPhasePort, build_phase_query, phase_evidence,
)
from luggage_planning.joint_operation.planner import (
    JointOperationPlanner, LocalEndpointEvidence, LocalJointBranch,
)
from test_joint_operation_endpoints_native import native_stack, candidate_for

pytestmark = pytest.mark.skipif(not os.environ.get('JOINT_NATIVE_PHASE_REPLAY_EXECUTABLE'),
                               reason='explicit installed phase-native gate')


def port(stack):
    value = NativeOperationPhasePort(stack.node, max_query_s=3.,
        recorder=lambda kind, raw: stack.record('phase', kind, raw))
    assert value.client.wait_for_service(timeout_sec=5.)
    return value


def test_partial_native_branch_survives_controlled_expiry_and_independent_full_certificate(native_stack):
    stack = native_stack
    identity, start, candidate = candidate_for(stack.model)
    query = build_phase_query(candidate, 'PICK', request_id='partial-native', budget_s=3.)
    request_path, response_path = stack.directory/'partial-request.cdr', stack.directory/'partial-response.cdr'
    request_path.write_bytes(serialize_message(query))
    command = [os.environ['JOINT_NATIVE_PHASE_REPLAY_EXECUTABLE'], str(request_path), str(response_path),
        'expire_after_branch', '--ros-args', '--params-file', str(stack.directory/'parameters.yaml')]
    with (stack.directory/'partial-replay.log').open('wb') as log:
        completed = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT, timeout=15.)
    assert completed.returncode == 0
    response = deserialize_message(response_path.read_bytes(), CheckOperationLocalPhaseV1.Response)
    partial = phase_evidence(response, query, deadline=time.monotonic()+2.)
    assert partial.valid and not partial.complete and partial.reason == 'DEADLINE'
    assert partial.processed_seed_indices == (0, 1)
    assert partial.branches[0].seed_indices == (1,)
    phases = port(stack)
    place = phases.solve_phase(candidate, 'PLACE', request_id='partial-place',
        deadline=time.monotonic()+5., cancelled=lambda: False)
    assert place.valid, place.reason
    def branches(result):
        return tuple(LocalJointBranch(result.phase+':'+str(branch.seed_indices),
            branch.incoming, branch.outgoing) for branch in result.branches)
    class KnownWitnesses:
        def solve(self, value, **kwargs):
            assert value is candidate
            return LocalEndpointEvidence(candidate.candidate_id, identity.model_sha256,
                candidate.scenes.digests, candidate.predicted_attachment.digest(), True,
                'independently completed phase witnesses', branches(partial), branches(place))
    planner = JointOperationPlanner(KnownWitnesses(), stack.connections, stack.certifier,
        velocity_scale=.2, acceleration_scale=.1, certification_reserve_s=2.5)
    result = planner.prepare(identity, start, (candidate,), budget_s=12.)
    assert result.status == 'PLAN_READY', result.trace
    assert len(result.plan.legs) == 6
    assert stack.model.matches(result.plan.legs[1].knots[-1].positions, candidate.world_from_pick_tool)
    (stack.directory/'partial-certified.json').write_text(json.dumps(dict(
        plan_digest=result.plan.plan_digest, certificate_id=result.plan.certificate_id,
        partial_request_id=partial.request_id, processed_seeds=partial.processed_seed_indices,
        trace=result.trace), indent=2))


def call(stack, client, query):
    stack.record('comparison', 'request', serialize_message(query))
    ready = threading.Event()
    future = client.call_async(query)
    future.add_done_callback(lambda _: ready.set())
    assert ready.wait(8.)
    response = future.result()
    stack.record('comparison', 'response', serialize_message(response))
    return response


def test_phase_and_legacy_share_current_collision_conditions_and_keep_close_paths(native_stack):
    from luggage_planning.joint_operation.endpoints import build_local_query
    from moveit_msgs.msg import CollisionObject
    from geometry_msgs.msg import Pose
    from shape_msgs.msg import SolidPrimitive
    stack = native_stack
    _, _, candidate = candidate_for(stack.model)
    phases = port(stack)
    query = build_phase_query(candidate, 'PICK', request_id='two-seeds', budget_s=3., seed_indices=(1, 2))
    # Two identical IK hints still represent independently checked seed results.
    hint = list(query.entry_seed_joints_flat[6:12])
    query.entry_seed_joints_flat = [100.]*6+hint+hint
    response = call(stack, phases.client, query)
    result = phase_evidence(response, query, deadline=time.monotonic()+2.)
    assert result.complete and len(result.branches) == 2, result.reason
    assert max(abs(a-b) for a, b in zip(result.branches[0].incoming[-1], result.branches[1].incoming[-1])) < .05
    old = build_local_query(candidate, service=CheckGraspLocalPaths, request_id='legacy-positive', budget_s=3.)
    legacy = call(stack, stack.endpoints.client, old)
    assert legacy.complete and legacy.pick_branches and legacy.place_branches
    obstacle = CollisionObject()
    obstacle.id, obstacle.header.frame_id, obstacle.operation = 'current-pick-obstacle', 'world', CollisionObject.ADD
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = candidate.pick_approach.translation
    pose.orientation.w = 1.
    obstacle.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[.4]*3)]
    obstacle.primitive_poses = [pose]
    for value in (old, query): value.scene.world.collision_objects.append(obstacle)
    old.request_id, query.request_id = 'legacy-collision', 'phase-collision'
    rejected_old = call(stack, stack.endpoints.client, old)
    rejected_phase = call(stack, phases.client, query)
    assert not rejected_old.pick_branches and rejected_old.reason == 'NO_PICK_LOCAL_BRANCH'
    assert rejected_phase.complete and not rejected_phase.branches and rejected_phase.reason == 'NO_LOCAL_BRANCH'
