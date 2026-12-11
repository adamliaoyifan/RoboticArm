"""Behavioral controls for exact-binding necessary target collision proofs."""
import copy
from dataclasses import replace
import hashlib
import json
import math
import time
from types import SimpleNamespace as NS

import pytest
from geometry_msgs.msg import Pose
from luggage_msgs.srv import CheckGraspLocalPaths
from moveit_msgs.msg import AllowedCollisionEntry, CollisionObject, PlanningScene
from rclpy.serialization import deserialize_message, serialize_message
from shape_msgs.msg import Mesh, SolidPrimitive

from luggage_planning.joint_operation.endpoints import NativeOperationEndpointPort
from luggage_planning.joint_operation.target_geometry_prefilter import prefilter_place_targets
from test_joint_operation_endpoints import response
from test_joint_operation_planner import fixture


def pose(x=0., y=0., z=0., yaw=0.):
    result = Pose()
    result.position.x, result.position.y, result.position.z = float(x), float(y), float(z)
    result.orientation.z, result.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return result


def box(name='obstacle', *, center=(0., 0., 0.), dimensions=(1., 1., 1.)):
    result = CollisionObject(id=name, operation=CollisionObject.ADD)
    result.header.frame_id = 'world'
    result.pose = pose()
    result.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(dimensions))]
    result.primitive_poses = [pose(*center)]
    return result


def query(*objects):
    result = CheckGraspLocalPaths.Request()
    result.request_id, result.snapshot_id, result.model_sha256 = 'request', 'snapshot', 'model'
    result.box_wdh = [1., 1., 1.]
    result.box_from_tcp = pose()
    result.place_box_world = pose()
    result.place_entry_world = pose(z=3.)
    result.scene.world.collision_objects = list(objects)
    return result


@pytest.mark.parametrize('x, rejected', [(0., True), (.9, True), (1., False), (1.1, False)])
def test_strict_overlap_touching_and_separation(x, rejected):
    result = prefilter_place_targets(query(box(center=(x, 0., 0.))))
    assert result.rejected == rejected
    assert result.checked_boxes == 1
    if rejected:
        assert [w.phase for w in result.collisions] == ['place_release']


def test_entry_uses_actual_box_from_tool_and_both_object_pose_levels():
    obstacle = box(center=(1., 0., 0.), dimensions=(.4, .4, .4))
    obstacle.pose = pose(2., 1., 0., yaw=math.pi / 2)
    request = query(obstacle)
    request.place_box_world = pose(10.)
    request.place_entry_world = pose(2., 3., 0., yaw=math.pi / 2)
    request.box_from_tcp = pose(1., 0., 0.)
    result = prefilter_place_targets(request)
    assert [w.phase for w in result.collisions] == ['place_entry']
    request.box_from_tcp = pose()
    assert not prefilter_place_targets(request).rejected


def test_oriented_boxes_are_not_replaced_by_axis_aligned_bounds():
    obstacle = box(center=(0., .5, 0.), dimensions=(2., .1, .1))
    obstacle.primitive_poses[0] = pose(0., .5, 0., yaw=math.pi / 4)
    request = query(obstacle)
    request.box_wdh = [2., .1, .1]
    request.place_box_world = pose(yaw=math.pi / 4)
    assert not prefilter_place_targets(request).rejected
    obstacle.primitive_poses[0].position.y = .05
    assert prefilter_place_targets(request).rejected


@pytest.mark.parametrize('mode, rejected', [
    ('deny', True), ('allow', False), ('default', False), ('conflicting_default', False),
    ('explicit_over_default', True), ('asymmetric', False), ('malformed', False),
])
def test_acm_permissions_never_turn_allowed_contact_into_veto(mode, rejected):
    request = query(box())
    acm = request.scene.allowed_collision_matrix
    if mode in ('deny', 'allow', 'explicit_over_default', 'asymmetric', 'malformed'):
        acm.entry_names = ['prior-local-box', 'obstacle']
        acm.entry_values = [AllowedCollisionEntry(enabled=[False, mode == 'allow']),
                            AllowedCollisionEntry(enabled=[mode in ('allow', 'asymmetric'), False])]
    if mode in ('default', 'conflicting_default', 'explicit_over_default'):
        acm.default_entry_names, acm.default_entry_values = ['obstacle'], [True]
    if mode == 'conflicting_default':
        acm.default_entry_names.append('prior-local-box')
        acm.default_entry_values.append(False)
    if mode == 'malformed':
        acm.entry_values[0].enabled = [False]
        with pytest.raises(ValueError, match='INVALID_ACM'):
            prefilter_place_targets(request)
        return
    assert prefilter_place_targets(request).rejected == rejected
    assert not prefilter_place_targets(query(box('suction_panel'))).rejected


@pytest.mark.parametrize('kind', ['frame', 'mesh', 'sphere', 'move', 'duplicate', 'bad_pose', 'diff'])
def test_uninterpreted_inputs_defer_to_native_without_geometry_clearance_claim(kind):
    request = query(box())
    obstacle = request.scene.world.collision_objects[0]
    if kind == 'frame': obstacle.header.frame_id = 'elfin_link6'
    elif kind == 'mesh':
        obstacle.primitives, obstacle.primitive_poses, obstacle.meshes = [], [], [Mesh()]
    elif kind == 'sphere': obstacle.primitives[0].type = SolidPrimitive.SPHERE
    elif kind == 'move': obstacle.operation = CollisionObject.MOVE
    elif kind == 'duplicate': request.scene.world.collision_objects.append(copy.deepcopy(obstacle))
    elif kind == 'bad_pose': obstacle.primitive_poses[0].orientation.w = 0.
    else: request.scene.is_diff = True
    result = prefilter_place_targets(request)
    assert not result.rejected
    assert result.deferred_objects > 0 or kind == 'diff'


def test_default_outer_pose_is_identity_and_dimensions_are_the_actual_payload():
    obstacle = box(center=(.8, 0., 0.), dimensions=(.2, .2, .2))
    obstacle.pose = Pose()
    request = query(obstacle)
    assert not prefilter_place_targets(request).rejected
    request.box_wdh = [2., 1., 1.]
    assert prefilter_place_targets(request).rejected


def test_native_tolerance_can_resolve_tiny_overlap_so_prefilter_defers():
    request = query(box(center=(.99995, 0., 0.)))
    assert not prefilter_place_targets(request).rejected
    # A long eccentric attachment has a larger rotational displacement bound.
    request.scene.world.collision_objects[0].primitive_poses[0].position.x = .995
    assert prefilter_place_targets(request).rejected
    request.box_from_tcp = pose(10.)
    assert not prefilter_place_targets(request).rejected


def test_same_labels_do_not_reuse_geometry_when_scene_acm_payload_or_target_changes():
    request = query(box())
    assert prefilter_place_targets(request).rejected
    request.scene.world.collision_objects[0].primitive_poses[0].position.x = 3.
    assert not prefilter_place_targets(request).rejected
    request.place_box_world.position.x = 3.
    assert prefilter_place_targets(request).rejected
    request.scene.allowed_collision_matrix.default_entry_names = ['obstacle']
    request.scene.allowed_collision_matrix.default_entry_values = [True]
    assert not prefilter_place_targets(request).rejected


def port_candidate():
    _, candidate = fixture()
    scene = deserialize_message(candidate.scenes.pick.scene_cdr, PlanningScene)
    obstacle = box('blocking-release', dimensions=(3., 3., 3.))
    obstacle.pose = pose(*candidate.world_from_release_box.translation)
    scene.world.collision_objects.append(obstacle)
    phases = replace(candidate.scenes,
        pick=replace(candidate.scenes.pick, scene_cdr=serialize_message(scene)))
    return replace(candidate, scenes=phases)


@pytest.mark.parametrize('place_only', [False, True])
def test_production_endpoint_blocks_rpc_and_preserves_exact_replay_input(place_only):
    calls, records = [], []
    client = NS(service_is_ready=lambda: True, call_async=lambda value: calls.append(value))
    port = NativeOperationEndpointPort(NS(create_client=lambda *args: client),
        recorder=lambda kind, raw: records.append((kind, raw)))
    candidate = port_candidate()
    before = candidate.scenes.pick.scene_cdr
    result = port.solve(candidate, request_id='req', deadline=time.monotonic()+10.,
                        cancelled=lambda: False, place_only=place_only)
    assert not result.complete and result.reason == 'BOUND_PLACE_TARGET_COLLISION'
    assert calls == [] and candidate.scenes.pick.scene_cdr == before
    assert [name for name, _ in records] == ['prefilter_request', 'prefilter']
    receipt = json.loads(records[-1][1])
    submitted = deserialize_message(records[0][1], CheckGraspLocalPaths.Request)
    assert receipt['request_sha256'] == hashlib.sha256(records[0][1]).hexdigest()
    assert receipt['snapshot_id'] == submitted.snapshot_id
    assert receipt['native_submitted'] is False
    assert any(w['object_id'] == 'blocking-release' for w in receipt['collisions'])


def test_native_deadline_is_not_cached_as_unreachable():
    calls = []
    def submit(request):
        calls.append(request)
        result = response(request)
        if len(calls) == 1:
            result.complete, result.reason = False, 'DEADLINE'
        return NS(done=lambda: True, add_done_callback=lambda callback: callback(None), result=lambda: result)
    client = NS(service_is_ready=lambda: True, call_async=submit)
    port = NativeOperationEndpointPort(NS(create_client=lambda *args: client))
    _, candidate = fixture()
    first = port.solve(candidate, request_id='req', deadline=time.monotonic()+10., cancelled=lambda: False)
    second = port.solve(candidate, request_id='req', deadline=time.monotonic()+10., cancelled=lambda: False)
    assert first.reason == 'DEADLINE' and second.complete
    assert len(calls) == 2


@pytest.mark.parametrize('blocked', [False, True])
def test_candidate_hook_checks_before_native_readiness_and_preserves_rejections(blocked):
    records = []
    port = NativeOperationEndpointPort(NS(create_client=lambda *args: None),
        recorder=lambda kind, raw: records.append((kind, raw)))
    candidate = port_candidate() if blocked else fixture()[1]
    result = port.prefilter(candidate, request_id='req', deadline=time.monotonic()+10.,
                            cancelled=lambda: False)
    assert result.rejected == blocked
    assert [name for name, _ in records] == (['prefilter_request'] if blocked else []) + ['candidate_prefilter']
    receipt = json.loads(records[-1][1])
    assert receipt['native_submitted'] is False and receipt['snapshot_id']
    if blocked:
        assert receipt['request_sha256'] == hashlib.sha256(records[0][1]).hexdigest()
    records.clear()
    assert port.prefilter(candidate, request_id='req', deadline=0.,
                          cancelled=lambda: False).reason == 'CANCELLED_OR_DEADLINE'
    assert records == []


def test_frozen_extents_match_uncached_sat_for_rotations_and_boundaries(monkeypatch):
    import numpy as np
    from luggage_planning.joint_operation import target_geometry_prefilter as module
    cached_overlap = module._overlap
    def uncached(left, left_half, right, right_half, **ignored):
        return cached_overlap(left, left_half, right, right_half)
    for yaw in (0., .37, math.pi/2, -.83):
        for x in (0., .5, np.nextafter(1.,0.), 1., np.nextafter(1.,2.), 1.5):
            obstacle = box(center=(x,.1,0.), dimensions=(1.,.7,.6))
            obstacle.primitive_poses[0].orientation = pose(yaw=-yaw).orientation
            request = query(obstacle, box('second',center=(0.,0.,3.)))
            request.place_box_world = pose(yaw=yaw)
            index = module.TargetSceneIndex(request.scene)
            assert not index.world_extents.flags.writeable
            assert index.world_extents.flags.c_contiguous
            assert index.world_extents.flags.owndata
            monkeypatch.setattr(module,'_overlap',cached_overlap)
            cached = module.prefilter_place_targets(request,scene_index=index)
            monkeypatch.setattr(module,'_overlap',uncached)
            assert module.prefilter_place_targets(request,scene_index=index) == cached


def test_vector_broad_phase_matches_scalar_all_pair_sat_order():
    import numpy as np
    from luggage_planning.joint_operation import target_geometry_prefilter as module
    rng = np.random.default_rng(20261209)
    for count in (0, 1, 31):
        objects = []
        for i in range(count):
            obj = box(str(i), center=tuple(rng.uniform(-1, 1, 3)),
                      dimensions=tuple(rng.uniform(.01, 2., 3)))
            obj.primitive_poses[0] = pose(*rng.uniform(-1, 1, 3), yaw=rng.uniform(-math.pi, math.pi))
            objects.append(obj)
        request = query(*objects)
        for x in (np.nextafter(1., 0.), 1., np.nextafter(1., 2.)):
            request.place_box_world = pose(x, yaw=.27)
            index = module.TargetSceneIndex(request.scene)
            actual = module.prefilter_place_targets(request, scene_index=index)
            # Force every broad-phase pair through the original exact SAT.
            # This oracle can be slower but cannot omit a collision.
            index.world_extents = np.full((count, 3), np.inf)
            expected = module.prefilter_place_targets(request, scene_index=index)
            assert actual == expected
