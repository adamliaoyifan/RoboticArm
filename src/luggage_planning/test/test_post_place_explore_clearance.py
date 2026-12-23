"""Private geometry and pre-dispatch exploration state transitions."""
from dataclasses import replace
import json
from types import SimpleNamespace as NS
import time

from geometry_msgs.msg import Point, Pose
from moveit_msgs.msg import CollisionObject, LinkPadding, PlanningScene
import pytest
from rclpy.serialization import deserialize_message, serialize_message
from shape_msgs.msg import Mesh, MeshTriangle

from luggage_planning.joint_operation import certification
from luggage_planning.joint_operation.contracts import JointKnot, OperationLeg, OPERATION_JOINTS
from luggage_planning.joint_operation.exploration_clearance import (
    ClearanceRefused, covered_container_object, proposal_snapshot)
from luggage_planning.joint_operation.motion import MotionOutcome
from luggage_planning.joint_operation.post_place_explore import PostPlaceExplorer
from luggage_planning.placement_prior.contracts import Snapshot, Transform


def test_proposal_encloses_uld_face_preserves_padding_and_pinned_acm():
    scene = PlanningScene()
    pose = Pose()
    pose.position.y = -1.
    pose.orientation.z = 1.
    pose.orientation.w = 0.
    mesh_pose = Pose()
    mesh_pose.position.x = .5
    mesh_pose.orientation.w = 1.
    mesh = Mesh(vertices=[Point(), Point(x=.25), Point(y=.5)],
                triangles=[MeshTriangle(vertex_indices=[0, 1, 2])])
    obj = CollisionObject(id='uld', pose=pose, meshes=[mesh], mesh_poses=[mesh_pose])
    obj.header.frame_id = 'world'
    scene.world.collision_objects = [obj]
    scene.link_padding = [LinkPadding(link_name='camera_link', padding=.01)]
    pinned = Snapshot('scene', 1, 'geometry', 'model', Transform((0.,)*3, (0., 0., 0., 1.)),
                      b'surface', serialize_message(scene), proposal_scene_hash='old')
    proposal = proposal_snapshot(pinned, 'uld')
    assert pinned.identity != proposal.identity and pinned.proposal_identity != proposal.proposal_identity
    assert deserialize_message(pinned.scene_cdr, PlanningScene) == scene
    enlarged = deserialize_message(proposal.scene_cdr, PlanningScene)
    assert enlarged.link_padding == scene.link_padding
    assert enlarged.allowed_collision_matrix == scene.allowed_collision_matrix
    obstacle, = enlarged.world.collision_objects
    covered = covered_container_object(scene, 'uld')
    assert covered == obstacle and covered.operation == CollisionObject.ADD
    assert covered.header == obj.header and covered.pose == pose and covered.mesh_poses == [mesh_pose]
    assert covered.meshes[0] is not mesh and covered.pose is not obj.pose
    assert scene == deserialize_message(pinned.scene_cdr, PlanningScene)
    assert obstacle.meshes == [mesh]
    box, = obstacle.primitives
    assert box.dimensions == pytest.approx([.256, .506, .006])
    assert obstacle.primitive_poses[0].position == Point(x=.625, y=.25)
    scene.allowed_collision_matrix.default_entry_names = ['camera_link']
    scene.allowed_collision_matrix.default_entry_values = [True]
    with pytest.raises(ValueError, match='TOOL_ARM_ACM'):
        proposal_snapshot(replace(pinned, scene_cdr=serialize_message(scene)), 'uld')


@pytest.mark.parametrize('count', [0, 2])
def test_cover_requires_exactly_one_admitted_container(count):
    scene = PlanningScene()
    scene.world.collision_objects = [CollisionObject(id='uld') for _ in range(count)]
    with pytest.raises(ValueError, match='EXPLORATION_ULD_REQUIRED'):
        covered_container_object(scene, 'uld')


@pytest.fixture
def case(monkeypatch):
    zero = (0.,)*6
    leg = OperationLeg('post_place_explore', 'retreat', 'view', 'scene', 1, OPERATION_JOINTS,
                       (JointKnot(zero, zero, zero, (), 0),
                        JointKnot((.1,)*6, zero, zero, (), 2000000000)))
    state = NS(proofs=[], native=[], outcomes=[], records=[], sent=[], leg=leg)
    explorer = object.__new__(PostPlaceExplorer)
    ports = NS(deadline=time.monotonic()+300., cancelled=lambda:False,
               snapshot=NS(scene_cdr=b'pin'), model=NS(model_sha256='model'),
               joints=lambda:None, geometry=None, plan=NS(identity=NS(request_id='operation')),
               native=NS(velocity_limits=(1.,)*6, acceleration_limits=(1.,)*6),
               source_current=lambda *args:True, retryable_change=False)
    ports.capture = lambda: setattr(ports, 'snapshot', NS(scene_cdr=b'replaced'))
    explorer.ports = ports
    explorer.refresh_attempts = 2
    explorer.view_reads = 1
    explorer.record = lambda name, data:state.records.append(json.loads(data))
    explorer.postprocessor = None

    def prove(trajectory, snapshot, **kwargs):
        state.proofs.append((snapshot, trajectory))
        return len(state.proofs)

    def certify(candidate, limit):
        state.native.append((ports.snapshot, candidate))
        return len(state.native), 'valid'

    def execute(candidate, **kwargs):
        assert kwargs['validate_current'](candidate) == (len(state.native), 'valid')
        assert kwargs['clearance'] == len(state.native)
        assert kwargs['snapshot'] is ports.snapshot
        state.sent.append(candidate)
        return state.outcomes.pop(0)

    monkeypatch.setattr(certification, '_valid_response', lambda *_:'')
    explorer.motion = NS(exploration_guard=NS(prove=prove), execute_observation=execute)
    explorer.certify = certify
    state.explorer = explorer
    return state


def timed_leg(leg, angles, duration_ns):
    return replace(leg, knots=tuple(
        replace(leg.knots[0], positions=(angle,) + (0.,)*4 + (-angle,),
                time_from_start_ns=i * duration_ns // (len(angles)-1))
        for i, angle in enumerate(angles)))


@pytest.mark.parametrize('angles,duration_ns,reason', [
    ((0., .1), 60_000_000_001, 'EXPLORATION_EXCESSIVE_DURATION'),
    ((0., 5.51), 40_000_000_000, 'EXPLORATION_EXCESSIVE_JOINT_STEP'),
    ((4.5, -5.75, 1.314), 50_000_000_000, 'EXPLORATION_EXCESSIVE_JOINT_STEP'),
    ((-3., 0., 3.01), 40_000_000_000, 'EXPLORATION_EXCESSIVE_JOINT_EXCURSION'),
    ((0., 2., 0., 2., 0.), 50_000_000_000, 'EXPLORATION_EXCESSIVE_JOINT_TRAVEL'),
])
def test_quality_refusal_is_not_clearance(case, angles, duration_ns, reason):
    leg = timed_leg(case.leg, angles, duration_ns)
    assert not case.explorer.move(leg)
    assert not case.sent
    assert case.records[-1]['reason'] == reason
    assert case.records[-1]['minimum_m'] is None


def test_clean_path_at_inclusive_limits_passes(case):
    leg = timed_leg(case.leg, (-3., 2.5, 3., 1.5), 60_000_000_000)
    case.outcomes.append(MotionOutcome(True, True, True, 'ok'))
    assert case.explorer.move(leg)
    assert case.sent == [leg]


@pytest.mark.parametrize('times', [(), (0,), (-1, 1), (0, 0), (0, 2, 1),
                                  (0, float('inf')), (0, float('nan'), 2)])
def test_invalid_times_or_point_count_refused_before_serialization(case, times):
    leg = replace(case.leg, knots=tuple(replace(case.leg.knots[0], time_from_start_ns=t)
                                       for t in times))
    assert not case.explorer.move(leg)
    assert case.records[-1]['reason'] == 'EXPLORATION_INVALID_TRAJECTORY'
    assert not case.proofs and not case.sent


@pytest.mark.parametrize('value', [float('inf'), float('nan')])
def test_nonfinite_positions_refused_before_serialization(case, value):
    # JointKnot rejects these at construction. Exercise the boundary independently.
    bad = NS(positions=(0.,)*5 + (value,), time_from_start_ns=1)
    leg = replace(case.leg, knots=(case.leg.knots[0], bad))
    assert not case.explorer.move(leg)
    assert case.records[-1]['reason'] == 'EXPLORATION_INVALID_TRAJECTORY'
    assert not case.proofs and not case.sent


@pytest.mark.parametrize('original_peak,optimized_peak,accepted', [
    (4., None, False), (.5, 4., False), (4., .5, True),
])
def test_quality_gate_uses_selected_trajectory(case, original_peak, optimized_peak, accepted):
    raw = timed_leg(case.leg, (0., original_peak, 0.), 55_000_000_000)
    adopted = optimized_peak is not None
    selected = timed_leg(raw, (0., optimized_peak, 0.), 50_000_000_000) if adopted else raw

    def improve(leg, certificates, spans, **kwargs):
        if adopted:
            certificates = kwargs['certify'](selected, case.explorer.ports.deadline)
        return NS(reason='CERTIFIED_NET_IMPROVEMENT' if adopted else 'NO_NET_GAIN',
                  adopted=adopted, elapsed_s=.01, trajectory=selected, certificate=certificates)

    case.explorer.postprocessor = NS(improve=improve, budget=NS(remaining_s=4.))
    case.outcomes.append(MotionOutcome(True, True, True, 'ok'))
    assert case.explorer.move(raw, ('span',)) is accepted
    assert case.records[0]['adopted'] is adopted
    if accepted:
        assert case.sent == [selected]
    else:
        assert case.records[-1]['reason'] == 'EXPLORATION_EXCESSIVE_JOINT_TRAVEL'
        assert not case.sent


def test_source_refresh_after_invalidated_optimization_still_checks_quality(case):
    explorer = case.explorer
    explorer.ports.retryable_change = True
    explorer.postprocessor = NS(budget=NS(remaining_s=4.), improve=lambda *a, **kw: NS(
        trajectory=None, adopted=False, reason='INPUT_INVALID_OR_STOPPED', elapsed_s=.01))
    leg = timed_leg(case.leg, (0., 4., 0.), 50_000_000_000)
    assert not explorer.move(leg, ('span',))
    assert [s.scene_cdr for s, _ in case.native] == [b'pin', b'replaced']
    assert case.records[-1]['reason'] == 'EXPLORATION_EXCESSIVE_JOINT_TRAVEL'
    assert not case.sent


@pytest.mark.parametrize('enabled,spans', [(False, ()), (False, ('span',)), (True, ()), (True, ('span',))])
def test_unsafe_incumbent_never_optimized_or_sent(case, enabled, spans):
    explorer = case.explorer
    if enabled:
        explorer.postprocessor = NS(improve=lambda *a, **k:pytest.fail('unsafe incumbent'))
    def refused(*args, **kw):
        raise ClearanceRefused(.0005)
    explorer.motion.exploration_guard.prove = refused
    assert not explorer.move(case.leg, spans)
    assert case.records[-1]['minimum_m'] == .0005
    assert not case.sent


def test_rejected_optimizer_uses_only_guarded_incumbent(case):
    explorer = case.explorer
    raw = case.leg
    candidate = replace(raw, knots=(raw.knots[0], replace(raw.knots[-1], time_from_start_ns=10**9)))
    guard = explorer.motion.exploration_guard
    original = guard.prove
    def reject_optimized(trajectory, *args, **kw):
        token = original(trajectory, *args, **kw)
        if trajectory.points[-1].time_from_start.sec == 1:
            raise ClearanceRefused(.001)
        return token
    guard.prove = reject_optimized
    def improve(leg, certificates, spans, **kwargs):
        assert kwargs['certify'](candidate, explorer.ports.deadline) is None
        return NS(reason='CERTIFICATION_REJECTED', adopted=False, elapsed_s=.01,
                  trajectory=leg, certificate=certificates)
    explorer.postprocessor = NS(improve=improve, budget=NS(remaining_s=4.))
    case.outcomes.append(MotionOutcome(True, True, True, 'ok'))
    assert explorer.move(raw, ('span',))
    assert len(case.proofs) == 2 and case.sent == [raw]


def test_valid_source_replacement_repeats_both_checks(case):
    case.explorer.ports.retryable_change = True
    case.outcomes.extend([MotionOutcome(False, True, False, 'CURRENT_SOURCE_CHANGED'),
                          MotionOutcome(True, True, True, 'ok')])
    assert case.explorer.move(case.leg)
    for calls in (case.native, case.proofs):
        assert [s.scene_cdr for s, _ in calls] == [b'pin', b'replaced']


@pytest.mark.parametrize('terminal', [True, False])
def test_submitted_failure_never_returns_to_view_selection(case, terminal):
    case.explorer.ports.retryable_change = True
    case.outcomes.append(MotionOutcome(False, terminal, True, 'controller fault'))
    with pytest.raises(ValueError, match='EXPLORATION_MOTION_(FAILED|UNRESOLVED)'):
        case.explorer.move(case.leg)
    assert case.sent == [case.leg]


def test_missing_proof_cannot_dispatch(case):
    case.explorer.motion.exploration_guard.prove = lambda *_a, **_kw: None
    with pytest.raises(ValueError, match='CLEARANCE_REQUIRED'):
        case.explorer.move(case.leg)
    assert not case.sent


def test_refresh_cannot_exceed_the_settled_view_read_cap(case):
    case.explorer.ports.retryable_change = True
    case.explorer.view_reads = 3
    case.outcomes.append(MotionOutcome(False, True, False, 'CURRENT_SOURCE_CHANGED'))
    with pytest.raises(ValueError, match='SOURCE_REFRESH_EXHAUSTED'):
        case.explorer.move(case.leg)
    assert len(case.native) == 1


def test_optimization_cannot_swallow_identity_failure(case):
    explorer = case.explorer
    guard = explorer.motion.exploration_guard
    original = guard.prove

    def invalid(*args, **kwargs):
        if case.proofs:
            raise ValueError('ULD_MODEL_MISMATCH')
        return original(*args, **kwargs)

    def improve(leg, certificates, spans, **kwargs):
        with pytest.raises(ValueError, match='ULD_MODEL_MISMATCH'):
            kwargs['certify'](leg, explorer.ports.deadline)
        return NS(reason='POSTPROCESS_ERROR', adopted=False, elapsed_s=.1,
                  trajectory=leg, certificate=certificates)

    guard.prove = invalid
    explorer.postprocessor = NS(improve=improve, budget=NS(remaining_s=4.))
    with pytest.raises(ValueError, match='ULD_MODEL_MISMATCH'):
        explorer.move(case.leg, ('span',))
    assert not case.sent
