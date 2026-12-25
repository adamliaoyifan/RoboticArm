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
    assert covered.header == obj.header and covered.pose == pose and covered.mesh_poses[0] == mesh_pose
    assert covered.meshes[0] is not mesh and covered.pose is not obj.pose
    assert scene == deserialize_message(pinned.scene_cdr, PlanningScene)
    assert len(obstacle.meshes) == 2 and obstacle.meshes[0] == mesh and not obstacle.primitives
    cover = obstacle.meshes[1]
    assert len(cover.vertices) == 8 and len(cover.triangles) == 12
    assert obstacle.mesh_poses[1] == Pose()
    coords = [(v.x, v.y, v.z) for v in cover.vertices]
    mins = [min(c[i] for c in coords) for i in range(3)]
    maxs = [max(c[i] for c in coords) for i in range(3)]
    assert [maxs[i] - mins[i] for i in range(3)] == pytest.approx([.256, .506, .006])
    assert [(mins[i] + maxs[i]) / 2 for i in range(3)] == pytest.approx([.625, .25, 0.])
    scene.allowed_collision_matrix.default_entry_names = ['camera_link']
    scene.allowed_collision_matrix.default_entry_values = [True]
    with pytest.raises(ValueError, match='TOOL_ARM_ACM'):
        proposal_snapshot(replace(pinned, scene_cdr=serialize_message(scene)), 'uld')


def test_multi_box_cover_packs_into_single_bvh_mesh_with_outward_normals():
    import numpy as np

    scene = PlanningScene()
    mesh = Mesh(
        vertices=[
            Point(x=0., y=0., z=0.), Point(x=.2, y=0., z=0.), Point(x=0., y=.2, z=0.),
            Point(x=1., y=1., z=1.), Point(x=1.2, y=1., z=1.), Point(x=1., y=1.2, z=1.),
        ],
        triangles=[
            MeshTriangle(vertex_indices=[0, 1, 2]),
            MeshTriangle(vertex_indices=[3, 4, 5]),
        ],
    )
    obj = CollisionObject(id='uld', pose=Pose(), meshes=[mesh], mesh_poses=[Pose()])
    obj.header.frame_id = 'world'
    scene.world.collision_objects = [obj]
    covered = covered_container_object(scene, 'uld')
    assert len(covered.meshes) == 2 and len(covered.primitives) == 0
    cover = covered.meshes[1]
    assert len(cover.vertices) == 16 and len(cover.triangles) == 24
    pts = np.array([[v.x, v.y, v.z] for v in cover.vertices])
    for box_idx in range(2):
        box_pts = pts[box_idx * 8:(box_idx + 1) * 8]
        centre = box_pts.mean(axis=0)
        for tri in cover.triangles[box_idx * 12:(box_idx + 1) * 12]:
            v0, v1, v2 = pts[list(tri.vertex_indices)]
            normal = np.cross(v1 - v0, v2 - v0)
            assert float(np.dot(normal, (v0 + v1 + v2) / 3. - centre)) > 0.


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
    state = NS(proofs=[], native=[], outcomes=[], records=[], refresh_scenes=[], sent=[], leg=leg)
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
    def record(name, data):
        if name == 'explore_refresh_scene.cdr':
            state.refresh_scenes.append(data)
        else:
            state.records.append(json.loads(data))

    explorer.record = record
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
    assert case.refresh_scenes == [b'replaced']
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
    assert case.refresh_scenes == [b'replaced']


def test_refresh_must_be_recorded_before_recertification(case):
    case.explorer.ports.retryable_change = True
    case.outcomes.append(MotionOutcome(False, True, False, 'CURRENT_SOURCE_CHANGED'))
    record = case.explorer.record

    def reject_refresh(name, data):
        if name == 'explore_refresh_scene.cdr':
            raise ValueError('OPERATION_EVIDENCE_CAP')
        record(name, data)

    case.explorer.record = reject_refresh
    with pytest.raises(ValueError, match='OPERATION_EVIDENCE_CAP'):
        case.explorer.move(case.leg)
    assert len(case.sent) == len(case.native) == len(case.proofs) == 1


def test_second_refresh_replaces_the_first_evidence(case):
    case.explorer.refresh_attempts = 3
    case.explorer.ports.retryable_change = True
    scenes = iter([b'first', b'second'])
    case.explorer.ports.capture = lambda: setattr(case.explorer.ports, 'snapshot', NS(scene_cdr=next(scenes)))
    case.outcomes.extend([MotionOutcome(False, True, False, 'CURRENT_SOURCE_CHANGED'),
                          MotionOutcome(False, True, False, 'CURRENT_SOURCE_REFUSED'),
                          MotionOutcome(True, True, True, 'ok')])
    assert case.explorer.move(case.leg)
    assert case.refresh_scenes == [b'first', b'second']
    assert [s.scene_cdr for s, _ in case.proofs] == [b'pin', *case.refresh_scenes]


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


@pytest.fixture
def winding(case, monkeypatch):
    from luggage_planning.joint_operation import post_place_explore as explore
    from luggage_planning.joint_operation.connection import constraint_span

    explorer = case.explorer
    ports = explorer.ports
    ports.model.urdf = NS(joints={j: dict(lower=-6.28, upper=6.28) for j in OPERATION_JOINTS})
    ports.static_world = NS(container_id='uld')
    ports.revision = 'scene'
    ports.joints = lambda: NS(stamp_ns=1)
    explorer.velocity_scale, explorer.acceleration_scale = .2, .1
    case.proposal = NS(scene_cdr=b'enlarged')
    case.calls = []
    case.start, case.goal = (0.,)*6, (.1,)*6
    case.rows = (case.start, (5.8,) + (0.,)*5, case.goal)
    case.retry_rows = (case.start, case.goal)
    case.failure = None

    def proposal(snapshot, container):
        assert snapshot is ports.snapshot and container == 'uld'
        return case.proposal

    def connect(snapshot, start, goal, *, request_id, deadline, cancelled, path_constraints):
        assert snapshot is case.proposal and (start, goal) == (case.start, case.goal)
        assert deadline == ports.deadline and cancelled is ports.cancelled
        case.calls.append((request_id, path_constraints))
        if path_constraints is not None and case.failure:
            return NS(success=False, reason=case.failure)
        rows = case.rows if path_constraints is None else case.retry_rows
        return NS(success=True, positions=rows,
                  constraint_spans=(constraint_span(start, goal, path_constraints),))

    monkeypatch.setattr(explore, 'proposal_snapshot', proposal)
    explorer.connection = NS(connect=connect)
    case.run = lambda: explorer.move(*explorer._connect(case.proposal, case.start, case.goal, 'view'))
    return case


def test_corridor_targets_only_excessive_short_spans_and_clamps_to_urdf(winding):
    from luggage_planning.joint_operation.post_place_explore import _winding_corridor
    from luggage_planning.joint_operation.trajectory_quality import EXPLORE_QUALITY_LIMITS

    # J2 winds but has a large raw span. J3 moves directly, J4 ends on
    # its limit. Only J1 and the reverse-direction J6 need a corridor.
    rows = [(-6.2, -3., 0., 6.1, 0., 6.2), (0., 3., .1, 0., 0., 0.),
            (-6.1, 3., .2, 6.28, 0., 6.1)]
    leg = replace(winding.leg, knots=tuple(
        replace(winding.leg.knots[0], positions=q, time_from_start_ns=i*10**9)
        for i, q in enumerate(rows)))
    constraints = _winding_corridor(leg, winding.explorer.ports.model.urdf)
    first, last = constraints.joint_constraints
    assert (first.joint_name, last.joint_name) == (OPERATION_JOINTS[0], OPERATION_JOINTS[-1])
    assert first.position - first.tolerance_below == pytest.approx(-6.28)
    assert last.position + last.tolerance_above == pytest.approx(6.28)
    for c, j in ((first, 0), (last, 5)):
        assert c.weight == 1.
        assert c.tolerance_above + c.tolerance_below <= EXPLORE_QUALITY_LIMITS.max_joint_step_rad / 4
        for q in (rows[0], rows[-1]):
            assert c.position - c.tolerance_below < q[j] < c.position + c.tolerance_above


@pytest.mark.parametrize('angles,reason', [
    ((5.8,), 'STEP'), ((3., 6.1, 3.), 'EXCURSION'), ((4.,), 'TRAVEL')])
def test_winding_retry_retains_constraint_and_repeats_both_certificates(winding, angles, reason):
    from moveit_msgs.msg import Constraints
    from luggage_planning.trajectory_postprocess.operation import span_indices

    case = winding
    # Give the excursion a corner so timing retains the intermediate knots.
    case.rows = (case.start, *((a, .1) + (0.,)*4 for a in angles), case.goal)
    optimized = []

    def improve(leg, certificates, spans, **kwargs):
        _, (cdr,) = span_indices(leg, spans)
        optimized.append(deserialize_message(cdr, Constraints))
        return NS(reason='NO_NET_GAIN', adopted=False, trajectory=leg,
                  certificate=certificates, elapsed_s=.1)

    case.explorer.postprocessor = NS(improve=improve, budget=NS(remaining_s=4.))
    case.outcomes.append(MotionOutcome(True, True, True, 'ok'))
    assert case.run()
    assert case.calls[0] == ('view', None)
    assert len(case.calls) == 2
    request_id, constraints = case.calls[1]
    assert request_id == 'view:corridor'
    assert optimized == [Constraints(), constraints]
    c, = constraints.joint_constraints
    assert c.joint_name == OPERATION_JOINTS[0]
    assert c.position-c.tolerance_below < 0. < .1 < c.position+c.tolerance_above
    receipt, = [r for r in case.records if 'bounds_rad' in r]
    assert receipt['reason'] == 'EXPLORATION_EXCESSIVE_JOINT_' + reason
    assert receipt['bounds_rad'] == {c.joint_name: [c.position-c.tolerance_below, c.position+c.tolerance_above]}
    for checks in (case.proofs, case.native):
        assert [s.scene_cdr for s, _ in checks] == [b'pin', b'pin']
    assert case.sent == [case.native[-1][1]]
    assert case.sent[0].trajectory_request_id == request_id


@pytest.mark.parametrize('failure', [None, 'PATH_CONSTRAINT', 'DEADLINE', 'NO_CONNECTION', 'STATE_CHECK_CAP'])
def test_winding_retry_stops_after_one_refusal(winding, failure):
    winding.failure = failure
    # A different joint winds on the recovery. No second corridor is allowed.
    winding.retry_rows = (winding.start, (0., 4.) + (0.,)*4, winding.goal)
    assert not winding.run()
    assert len(winding.calls) == 2 and not winding.sent
    assert winding.records[-1]['reason'] == (failure or 'EXPLORATION_EXCESSIVE_JOINT_TRAVEL')


@pytest.mark.parametrize('refusal', ['clearance', 'native', 'identity'])
def test_winding_retry_never_reuses_a_certificate(winding, monkeypatch, refusal):
    case = winding
    explorer = case.explorer
    if refusal == 'clearance':
        prove = explorer.motion.exploration_guard.prove

        def guard(*args, **kw):
            if case.proofs:
                raise ClearanceRefused(.001)
            return prove(*args, **kw)

        explorer.motion.exploration_guard.prove = guard
        assert not case.run()
        assert case.records[-1]['minimum_m'] == .001
        assert len(case.native) == 1
    elif refusal == 'native':
        monkeypatch.setattr(certification, '_valid_response',
                            lambda *args: 'CERTIFICATION_IDENTITY_MISMATCH' if len(case.native) == 2 else '')
        with pytest.raises(ValueError, match='CERTIFICATION_IDENTITY_MISMATCH'):
            case.run()
    else:
        case.failure = 'CONNECTION_IDENTITY_MISMATCH'
        with pytest.raises(ValueError, match=case.failure):
            case.run()
    assert len(case.calls) == 2 and not case.sent


@pytest.mark.parametrize('stop', ['expired', 'cancelled', 'insufficient'])
def test_corridor_respects_original_operation_deadline(winding, monkeypatch, stop):
    import luggage_planning.joint_operation.post_place_explore as module
    case = winding
    ports = case.explorer.ports
    now = [0.]
    ports.deadline = 300.
    ports.cancelled = lambda: stop == 'cancelled' and bool(case.native)
    monkeypatch.setattr(module.time, 'monotonic', lambda: now[0])
    certify = case.explorer.certify

    def after_certificate(*args):
        now[0] = 300. if stop == 'expired' else 299.99
        return certify(*args)

    case.explorer.certify = after_certificate
    if stop == 'insufficient':
        assert not case.run()
        assert case.records[-1]['reason'] == 'POST_PLACE_INSUFFICIENT_MOTION_TIME'
        assert len(case.calls) == 2
    else:
        with pytest.raises(ValueError, match='POST_PLACE_DEADLINE' if stop == 'expired' else 'POST_PLACE_CANCELLED'):
            case.run()
        assert len(case.calls) == 1
    assert not case.sent


def test_no_corridor_for_prior_constraints_long_raw_span_or_duration(winding):
    from moveit_msgs.msg import Constraints, JointConstraint
    from luggage_planning.joint_operation.connection import constraint_span
    case = winding
    for angles, duration, constraints in [
        ((0., 4., 0.), 50, Constraints(joint_constraints=[JointConstraint(joint_name=OPERATION_JOINTS[0])])),
        ((-3., 3.), 40, None),
        ((0., .1), 61, None),
    ]:
        leg = timed_leg(case.leg, angles, duration * 10**9)
        span = constraint_span(leg.knots[0].positions, leg.knots[-1].positions, constraints)
        assert not case.explorer.move(leg, (span,))
    assert not case.calls and not case.sent


@pytest.mark.parametrize('invalidate', ['original', 'retry'])
def test_refresh_rechecks_the_selected_path_without_resetting_corridor_retry(winding, invalidate):
    case = winding
    case.explorer.ports.retryable_change = True
    case.outcomes.append(MotionOutcome(True, True, True, 'ok'))
    optimized = []

    def improve(leg, certificates, spans, **kwargs):
        stage = 'retry' if leg.trajectory_request_id.endswith(':corridor') else 'original'
        optimized.append(stage)
        if stage == invalidate:
            return NS(reason='INPUT_INVALID_OR_STOPPED', trajectory=None, adopted=False, elapsed_s=.1)
        return NS(reason='NO_NET_GAIN', trajectory=leg, certificate=certificates, adopted=False, elapsed_s=.1)

    case.explorer.postprocessor = NS(improve=improve, budget=NS(remaining_s=4.))
    assert case.run()
    assert len(case.calls) == 2 and optimized == ['original', 'retry']
    assert case.sent == [case.native[-1][1]]
    assert case.sent[0].trajectory_request_id == 'view:corridor'
    expected = [b'pin', b'replaced' if invalidate == 'original' else b'pin', b'replaced']
    for checks in (case.proofs, case.native):
        assert [s.scene_cdr for s, _ in checks] == expected


@pytest.mark.parametrize('same_box', [True, False])
def test_zero_budget_skips_only_optional_freshness_for_the_same_box(case, same_box):
    explorer = case.explorer
    reads = []
    explorer.ports.source_current = lambda *args: reads.append('source') or True

    def improve(leg, certificates, spans, **kwargs):
        assert not same_box
        assert kwargs['current']()
        return NS(reason='NO_NET_GAIN', elapsed_s=.1, adopted=False, trajectory=leg, certificate=certificates)

    def execute(leg, **kwargs):
        assert kwargs['source_current']()
        return MotionOutcome(True, True, True, 'ok')

    explorer.postprocessor = NS(operation_id='operation' if same_box else 'previous',
                                budget=NS(remaining_s=0.), improve=improve)
    explorer.motion.execute_observation = execute
    assert explorer.move(case.leg, ('span',))
    assert len(reads) == (1 if same_box else 2)
    assert case.records[0]['reason'] == ('INSUFFICIENT_BUDGET' if same_box else 'NO_NET_GAIN')
