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
from luggage_planning.joint_operation.exploration_clearance import ClearanceRefused, proposal_snapshot
from luggage_planning.joint_operation.motion import MotionOutcome
from luggage_planning.joint_operation.post_place_explore import PostPlaceExplorer
from luggage_planning.placement_prior.contracts import Snapshot, Transform


def test_proposal_encloses_uld_face_preserves_padding_and_pinned_acm():
    scene = PlanningScene()
    pose = Pose()
    pose.orientation.w = 1.
    mesh = Mesh(vertices=[Point(), Point(x=.25), Point(y=.5)],
                triangles=[MeshTriangle(vertex_indices=[0, 1, 2])])
    obj = CollisionObject(id='uld', pose=pose, meshes=[mesh], mesh_poses=[pose])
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
    assert obstacle.meshes == [mesh]
    box, = obstacle.primitives
    assert box.dimensions == pytest.approx([.256, .506, .006])
    scene.allowed_collision_matrix.default_entry_names = ['camera_link']
    scene.allowed_collision_matrix.default_entry_values = [True]
    with pytest.raises(ValueError, match='TOOL_ARM_ACM'):
        proposal_snapshot(replace(pinned, scene_cdr=serialize_message(scene)), 'uld')


@pytest.fixture
def case(monkeypatch):
    zero = (0.,)*6
    leg = OperationLeg('post_place_explore', 'retreat', 'view', 'scene', 1, OPERATION_JOINTS,
                       (JointKnot(zero, zero, zero, (), 0),
                        JointKnot((.1,)*6, zero, zero, (), 2000000000)))
    state = NS(proofs=[], native=[], outcomes=[], records=[], sent=[], leg=leg)
    explorer = object.__new__(PostPlaceExplorer)
    ports = NS(deadline=time.monotonic()+30., cancelled=lambda:False,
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
