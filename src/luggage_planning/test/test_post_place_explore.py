"""Post-view adoption requires new source acquisition, not predicted FOV gain."""
import json
from types import SimpleNamespace as NS
import time
import numpy as np
import pytest
from luggage_planning.joint_operation.motion import MotionOutcome
from luggage_planning.joint_operation.post_place_explore import PostPlaceExplorer
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.geometry.interior_view_scorer import CameraIntrinsics
from luggage_mapping.source import OperationMapSource


def source(stamp):
    return OperationMapSource('scene', 'hull', 1, 1, stamp, stamp, 'a'*64, 'ros', 1, 'b'*64)


def integrated(previous, minimum, after, timeout):
    return NS(observed_revision=after+1, record=lambda: dict(revision=after+1))


@pytest.fixture(autouse=True)
def isolated_views(monkeypatch):
    import luggage_planning.joint_operation.post_place_explore as module
    monkeypatch.setattr(module, 'proposal_snapshot', lambda snapshot, container: snapshot)


def snapshots(*items):
    queue = iter(items)
    return lambda **kwargs: next(queue)


def test_retired_side_policy_refuses_before_creating_ports():
    with pytest.raises(ValueError, match='INVALID_POST_PLACE_COMPLETION_POLICY'):
        PostPlaceExplorer(None, None, None, max_views=1, refresh_attempts=1, settled=None,
                          checkpoint=None, record=None, completion_policy='legacy_sides')


@pytest.mark.parametrize('fresh', [True, False])
def test_new_view_must_integrate_after_settle_and_release(monkeypatch, fresh):
    import luggage_planning.joint_operation.post_place_explore as module
    initial=NS(source=source(5),accepted=False)
    stale=NS(source=source(9),accepted=True)
    latest=NS(source=source(11),accepted=True)
    captures=iter([stale,latest if fresh else stale,stale])
    identity=Transform((0.,0.,0.),(0.,0.,0.,1.));records=[];motion=[]
    ports=NS(released=True,release_stamp_ns=1,deadline=time.monotonic()+10,cancelled=lambda:False,
        container=identity,revision='scene',snapshot=NS(scene_cdr=b'pin', scene_content_hash='scene'),
        static_world=NS(container_id='uld'), map_port=NS(wait_for_integration=integrated),
        joints=lambda:NS(positions=(0.,)*6,stamp_ns=1),capture=lambda **kw:next(captures),
        model=NS(urdf=NS(tcp=lambda *a:np.eye(4)),path=()),
        plan=NS(identity=NS(request_id='operation'),legs=[NS(knots=[NS(positions=(0.,)*6)])]*4))
    def target(captured):
        ports.last_release_coverage=dict(accepted=captured.accepted,expected_columns=1,
            matched_columns=int(captured.accepted),missing_points_container=[] if captured.accepted else [(0.,0.,1.)])
        return captured.accepted,1
    ports.observed_target=target
    explorer=object.__new__(PostPlaceExplorer);explorer.ports=ports;explorer.config={}
    explorer.completion_policy='top_fresh';explorer.max_views=3 if fresh else 1;explorer.velocity_scale=.2;explorer.acceleration_scale=.1
    explorer.camera_geometry=lambda:(CameraIntrinsics(100,100,50,50),identity,identity)
    explorer.ik=NS(refine=lambda *a,**k:NS(success=True,joints=(.01,0.,0.,0.,0.,0.)))
    explorer.connection=NS(connect=lambda *a,**k:NS(success=True,constraint_spans=(),positions=((0.,)*6,(.01,0.,0.,0.,0.,0.))))
    explorer.checkpoint=lambda stage:None;explorer.settled=lambda:10
    explorer.record=lambda name,data:records.append(name)
    explorer.motion = NS(exploration_guard=None)
    explorer.move=lambda leg,spans:motion.append(leg) or True
    monkeypatch.setattr(module.time,'monotonic',lambda:0.)
    monkeypatch.setattr(module,'generate_interior_downward_views',lambda config:[dict(
        name='one',valid_geometry=True,camera_xyz=(0.,0.,2.),orientation_quat=(1.,0.,0.,0.))])
    if fresh:assert explorer.observe(initial,2) is latest
    else:
        with pytest.raises(ValueError,match='POST_PLACE_FRESH_OBSERVATION_UNAVAILABLE'):explorer.observe(initial,2)
    assert len(motion)==1 and motion[0].name=='post_place_explore'
    assert records.count('explore_view_observation.json')==(1 if fresh else 0)
    assert 'explore_proposal_scene.cdr' not in records


def test_lidar_only_post_place_explore_scores_without_camera_info(monkeypatch):
    from scipy.spatial.transform import Rotation
    import luggage_planning.joint_operation.post_place_explore as module

    initial = NS(source=source(5), accepted=False)
    latest = NS(source=source(11), accepted=True)
    captures = iter([latest])
    identity = Transform((0., 0., 0.), (0., 0., 0., 1.))
    # Rotate livox +Z horizontally toward +X so downward points (along -Z_world)
    # sit near 0 deg elevation (inside Mid-360S [-7, +52] deg cone).
    q_cam_to_lidar = tuple(Rotation.from_euler('xyz', [0., np.pi/2, 0.]).as_quat())
    tool_from_lidar = Transform((0., 0., 0.), q_cam_to_lidar)
    records, motion = [], []
    ports = NS(
        released=True, release_stamp_ns=1, deadline=time.monotonic() + 10,
        cancelled=lambda: False, container=identity, revision='scene', snapshot=NS(scene_cdr=b'pin', scene_content_hash='scene'),
        static_world=NS(container_id='uld'), map_port=NS(wait_for_integration=integrated),
        joints=lambda: NS(positions=(0.,)*6, stamp_ns=1), capture=lambda **kw: next(captures),
        model=NS(urdf=NS(joints={j:dict(lower=-6.,upper=6.) for j in module.OPERATION_JOINTS},tcp=lambda *a: np.eye(4)), path=()),
        plan=NS(identity=NS(request_id='op'), legs=[NS(knots=[NS(positions=(0.,)*6)])]*4),
    )
    def target(captured):
        ports.last_release_coverage = dict(
            accepted=captured.accepted, min_observed_ratio=.6, expected_columns=1,
            matched_columns=int(captured.accepted),
            missing_points_container=[] if captured.accepted else [(0., 0., 1.)],
        )
        return captured.accepted, 1
    ports.observed_target = target
    explorer = object.__new__(PostPlaceExplorer)
    explorer.ports, explorer.config = ports, {}
    explorer.completion_policy = 'top_fresh'
    explorer.map_sources = 'lidar'
    explorer.lidar_frame = 'livox_frame'
    explorer.max_views, explorer.velocity_scale, explorer.acceleration_scale = 1, .2, .1
    explorer.camera_geometry = lambda: (_ for _ in ()).throw(AssertionError('lidar mode must not require CameraInfo'))
    explorer.lidar_geometry = lambda: (identity, tool_from_lidar, identity)
    monkeypatch.setattr(module, '_probe_in_reach', lambda *args: True)
    explorer.ik = NS(refine=lambda *a, **k: NS(success=True, joints=(.01, 0., 0., 0., 0., 0.)))
    explorer.connection = NS(connect=lambda *a, **k: NS(success=True, constraint_spans=(), positions=((0.,)*6, (.01, 0., 0., 0., 0., 0.))))
    explorer.checkpoint = lambda stage: None
    explorer.settled = lambda: 10
    explorer.motion = NS(exploration_guard=object())
    explorer.record = lambda name, data: records.append((name, data))
    explorer.move = lambda leg, spans: motion.append(leg) or True
    monkeypatch.setattr(module.time, 'monotonic', lambda: 0.)
    monkeypatch.setattr(module, 'generate_interior_downward_views', lambda config: [dict(
        name='lidar_view', valid_geometry=True, camera_xyz=(0., 0., 2.), orientation_quat=(1., 0., 0., 0.))])
    assert explorer.observe(initial, 2) is latest
    proposal = next(i for i, (name, _) in enumerate(records) if name == 'explore_proposal.json')
    assert records[proposal-1] == ('explore_proposal_scene.cdr', b'pin')
    assert len(motion) == 1 and motion[0].name == 'post_place_explore'


def test_lidar_revisit_requires_above_top_visible_untried_pose(monkeypatch):
    from luggage_planning.joint_operation import post_place_explore as explore

    identity = Transform((0., 0., 0.), (0., 0., 0., 1.))
    def tcp(q, path):
        pose = np.eye(4)
        pose[2, 3] = q[0]
        return pose

    knots = [NS(positions=(h,)*6) for h in (.9, 1., 1.1, 1.2, 1.3)]
    ports = NS(container=identity, model=NS(urdf=NS(tcp=tcp), path=()),
               plan=NS(legs=[None, None, None, NS(knots=knots)]))
    monkeypatch.setattr(explore, 'projected_missing_mask_lidar',
                        lambda points, container, pose: [pose.translation[2] < 1.3])
    views = explore.carry_lidar_views(ports, [(0., 0., 1.)], identity, identity, {'carry_lidar_3'})
    assert len(views) == 1
    view = views[0]
    assert (view.count, view.name, view.camera.translation[2], view.seed) == (
        1, 'carry_lidar_2', 1.1, knots[2].positions)
    assert not explore.carry_lidar_views(ports, [], identity, identity, set())


def _carry_fallback_explorer(monkeypatch, *, ik_fails_carry_names=(), expected_columns=475,
                             min_observed_ratio=.6, real_probes=False):
    """lidar/top_fresh explorer where configured probes project every missing
    column (the phantom case the carry preference guards against) while each
    carry knot projects exactly one."""
    import luggage_planning.joint_operation.post_place_explore as module

    identity = Transform((0., 0., 0.), (0., 0., 0., 1.))

    def tcp(q, path):
        pose = np.eye(4)
        pose[2, 3] = q[0]
        return pose

    knots = [NS(positions=(h,) * 6) for h in (.9, 1., 1.1, 1.2, 1.3)]
    records, checkpoints = [], []
    ports = NS(
        released=True, release_stamp_ns=1, deadline=time.monotonic() + 10,
        cancelled=lambda: False, container=identity, revision='scene', snapshot=NS(scene_cdr=b'pin', scene_content_hash='scene'),
        static_world=NS(container_id='uld'), map_port=NS(wait_for_integration=integrated),
        joints=lambda: NS(positions=(0.,) * 6, stamp_ns=1), capture=None,
        model=NS(urdf=NS(joints={j:dict(lower=-6.,upper=6.) for j in module.OPERATION_JOINTS},tcp=tcp), path=()),
        plan=NS(identity=NS(request_id='operation'), legs=[None, None, None, NS(knots=knots)]),
    )

    def target(captured):
        ports.last_release_coverage = dict(
            accepted=captured.accepted, min_observed_ratio=min_observed_ratio, expected_columns=expected_columns,
            matched_columns=captured.matched,
            missing_points_container=[(0., 0., .5)] * captured.missing)
        return captured.accepted, 1

    def mask(points, container, pose):
        if pose.translation[2] >= 1.5:
            return [True] * len(points)
        return [i == 0 for i in range(len(points))]

    def refine(*args, request_id='', **kwargs):
        return NS(complete=True, reason="NO_VALID_IK", success=not any(n in request_id for n in ik_fails_carry_names),
                  joints=(.01, 0., 0., 0., 0., 0.))

    ports.observed_target = target
    explorer = object.__new__(PostPlaceExplorer)
    explorer.ports, explorer.config = ports, {}
    explorer.completion_policy = 'top_fresh'
    explorer.map_sources = 'lidar'
    explorer.lidar_frame = 'livox_frame'
    explorer.max_views, explorer.velocity_scale, explorer.acceleration_scale = 3, .2, .1
    explorer.ik = NS(refine=refine)
    explorer.connection = NS(connect=lambda *a, **k: NS(success=True, constraint_spans=(),
        positions=((0.,) * 6, (.01, 0., 0., 0., 0., 0.))))
    explorer.checkpoint = lambda stage: checkpoints.append(stage)
    explorer.settled = lambda: 10
    explorer.record = lambda name, data: records.append(name)
    explorer.refresh_attempts = 1
    explorer.postprocessor = None
    ports.model.model_sha256 = 'model'
    explorer._certificates = lambda leg, deadline: ('native', 'clearance')
    explorer.motion = NS(exploration_guard=None,
                         execute_observation=lambda *a, **kw: MotionOutcome(True, True, True, 'ok'))
    monkeypatch.setattr(module.time, 'monotonic', lambda: 0.)
    if real_probes:
        return explorer, checkpoints
    explorer.lidar_geometry = lambda: (identity, identity, identity)
    monkeypatch.setattr(module, '_probe_in_reach', lambda *args: True)
    monkeypatch.setattr(module, 'projected_missing_mask_lidar', mask)
    monkeypatch.setattr(module, 'generate_interior_downward_views', lambda config: [
        dict(name='interior_probe', valid_geometry=True, camera_xyz=(0., 0., 1.5),
             orientation_quat=(1., 0., 0., 0.)),
        dict(name='interior_other', valid_geometry=True, camera_xyz=(0., 0., 2.5),
             orientation_quat=(1., 0., 0., 0.))])
    return explorer, checkpoints


@pytest.mark.parametrize('all_refused', [False, True])
@pytest.mark.parametrize('matched,order', [
    (284, ['carry_lidar_0', 'interior_probe']),  # One carry column suffices.
    (35, ['interior_probe', 'interior_other']),  # Only the probes can finish.
])
def test_winding_refusal_preserves_measured_view_budget(monkeypatch, all_refused, matched, order):
    explorer, checkpoints = _carry_fallback_explorer(monkeypatch)
    explorer.ports.deadline = 300.
    explorer.max_views = 1
    records = []
    explorer.record = lambda name, data: records.append((name, json.loads(data)))

    def connect(snapshot, start, goal, **kwargs):
        winding = (start, (4.,) + (0.,)*5, goal)
        positions = winding if all_refused or not checkpoints else (start, goal)
        return NS(success=True, positions=positions, constraint_spans=())

    explorer.connection.connect = connect
    initial = NS(source=source(5), accepted=False, matched=matched, missing=475-matched)
    accepted = NS(source=source(11), accepted=True, matched=400, missing=75)
    explorer.ports.capture = snapshots(accepted)
    if all_refused:
        with pytest.raises(ValueError, match='BOUNDED_POST_PLACE_VIEWS_EXHAUSTED'):
            explorer.observe(initial, 2)
        assert len(checkpoints) == 3
    else:
        assert explorer.observe(initial, 2) is accepted
        assert checkpoints == ['post_place_explore:' + name for name in order]
    refusals = [r for name, r in records if name == 'explore_candidate_refused.json']
    assert len(refusals) == (3 if all_refused else 1)
    assert all(r['reason'] == 'EXPLORATION_EXCESSIVE_JOINT_TRAVEL' and r['minimum_m'] is None
               for r in refusals)
    assert records[-1][1]['executed_views'] == (0 if all_refused else 1)


def test_configured_views_resume_after_a_measured_carry_view(monkeypatch):
    # Base ranking: carry veto holds even though the probe projects all
    # missing columns and the carry knot projects one. Once a carry view has
    # executed, the veto must not force another near-empty carry view over a
    # full-projection configured view.
    explorer, checkpoints = _carry_fallback_explorer(monkeypatch)
    def cap(m, n):
        return NS(source=source(11), accepted=False, matched=m, missing=n)
    explorer.ports.capture = snapshots(cap(120, 355), cap(174, 301), cap(174, 301))
    with pytest.raises(ValueError, match='BOUNDED_POST_PLACE_VIEWS_EXHAUSTED'):
        explorer.observe(NS(source=source(5), accepted=False, matched=35, missing=440), 2)
    assert checkpoints == ['post_place_explore:carry_lidar_0',
                           'post_place_explore:interior_probe',
                           'post_place_explore:interior_other']


def test_carry_priority_survives_a_failed_carry_attempt(monkeypatch):
    # A carry pose that fails IK has not been measured, so the from-above
    # preference stays until some carry view executes.
    explorer, checkpoints = _carry_fallback_explorer(monkeypatch,
                                                     ik_fails_carry_names=('carry_lidar_0',))
    def cap(m, n):
        return NS(source=source(11), accepted=False, matched=m, missing=n)
    explorer.ports.capture = snapshots(cap(120, 355), cap(174, 301), cap(174, 301))
    with pytest.raises(ValueError, match='BOUNDED_POST_PLACE_VIEWS_EXHAUSTED'):
        explorer.observe(NS(source=source(5), accepted=False, matched=35, missing=440), 2)
    assert checkpoints == ['post_place_explore:carry_lidar_1',
                           'post_place_explore:interior_probe',
                           'post_place_explore:interior_other']


def test_wrist_view_uses_actual_lidar_cone_and_rejects_limits_and_repeats():
    import luggage_planning.joint_operation.post_place_explore as module
    identity = Transform((0., 0., 0.), (0., 0., 0., 1.))
    def tcp(q, path):
        pose = np.eye(4)
        pose[:3,:3] = module.Rotation.from_euler('y', q[4]).as_matrix()
        pose[2,3] = 1.
        return pose
    limits = {name: dict(lower=-1., upper=1.) for name in module.OPERATION_JOINTS}
    limits[module.OPERATION_JOINTS[5]]['upper'] = 0.
    ports = NS(container=identity, model=NS(urdf=NS(tcp=tcp, joints=limits), path=()),
               plan=NS(legs=[None]*3 + [NS(knots=[NS(positions=(0.,)*6)])]))
    def propose(tried=(), z=0.):
        return module.wrist_lidar_view(ports, [(1.,0.,z)], identity, identity, tried, 0)
    view = propose()
    assert view.count == 1 and view.seed[4] == pytest.approx(np.pi/4)
    assert propose({view.name}) is None
    assert propose(z=1.) is None
    # A different turn from the same wrist cannot take a second attempt,
    # even when there are no interior probes left.
    def current(tried):
        return module.wrist_lidar_view(ports, [(1., 0., 0.)], identity, identity, tried, 0,
                                       current=(0.,)*6)
    assert current(set()) is not None
    assert current({'wrist_lidar_current_0_-15'}) is None
    limits[module.OPERATION_JOINTS[4]]['upper'] = .5
    assert propose() is None


@pytest.fixture
def competing_wrists(monkeypatch):
    import luggage_planning.joint_operation.post_place_explore as module

    explorer, checkpoints = _carry_fallback_explorer(
        monkeypatch, expected_columns=556, min_observed_ratio=1.)
    explorer.max_views = 1
    explorer.ports.plan.legs[3].knots = [NS(positions=(0.,)*6)]

    def tcp(q, path):
        pose = np.eye(4)
        pose[:3, 3] = (q[4], q[5], 1.)
        return pose

    def projection(targets, container, scanner, highest):
        tilt, roll, z = scanner.translation
        if z == 1. and roll == 0. and tilt != 0.:
            return (540, 500.) if tilt < 0. else (556, 450.)
        return 1, 1.

    explorer.ports.model.urdf.tcp = tcp
    monkeypatch.setattr(module, '_lidar_projection', projection)
    return explorer, checkpoints


def test_wrist_selector_prioritizes_final_deficit_before_incidence(competing_wrists):
    from luggage_planning.joint_operation.post_place_explore import wrist_lidar_view

    explorer, _ = competing_wrists
    ports = explorer.ports
    args = ports, [(0., 0., .5)] * 556, ports.container, ports.container, set(), 1
    assert wrist_lidar_view(*args).count == 540
    assert wrist_lidar_view(*args, required_deficit=540).count == 540
    assert wrist_lidar_view(*args, required_deficit=556).count == 556


def test_single_view_keeps_wrist_covering_all_556_columns(competing_wrists):
    explorer, checkpoints = competing_wrists
    initial = NS(source=source(5), accepted=False, matched=0, missing=556)
    done = NS(source=source(11), accepted=True, matched=556, missing=0)
    explorer.ports.capture = snapshots(done)
    assert explorer.observe(initial, 2) is done
    assert checkpoints == ['post_place_explore:wrist_lidar_0_45_0']


@pytest.mark.parametrize('carry_visible', [1, 475])
@pytest.mark.parametrize('local_visible', [285, 225])
def test_blocked_carry_connection_tries_a_short_turn_from_measured_joints(
        monkeypatch, carry_visible, local_visible):
    import luggage_planning.joint_operation.post_place_explore as module
    explorer, checkpoints = _carry_fallback_explorer(monkeypatch)
    ports = explorer.ports
    measured = (.8, .1, .2, .3, 0., .1)
    ports.joints = lambda: NS(positions=measured, stamp_ns=1)

    def tcp(q, path):
        pose = np.eye(4)
        pose[2, 3] = q[0]
        pose[0, 3] = q[5] - measured[5]
        return pose

    def mask(points, container, pose):
        # A projection is only a proposal. Measured coverage decides completion.
        x, _, z = pose.translation
        count = carry_visible if z != measured[0] else 0
        if z == measured[0] and abs(x - np.pi / 12) < 1e-8:
            count = local_visible
        return [i < count for i in range(len(points))]

    ports.model.urdf.tcp = tcp
    monkeypatch.setattr(module, 'projected_missing_mask_lidar', mask)
    starts = []
    explorer.ik.refine = lambda snapshot, target, seed, **kw: NS(success=True, joints=seed)
    def connect(snapshot, start, goal, **kw):
        starts.append((start, goal))
        return NS(reason="NO_CONNECTION", success=len(starts) > 1, positions=(start, goal), constraint_spans=())

    explorer.connection.connect = connect
    initial = NS(source=source(5), accepted=False, matched=0, missing=475)
    accepted = NS(source=source(11), accepted=True, matched=400, missing=75)
    ports.capture = snapshots(accepted)
    assert explorer.observe(initial, 2) is accepted
    assert len(starts) == 2
    assert starts[1][0] == measured
    assert starts[1][1] == pytest.approx((*measured[:5], measured[5] + np.pi/12))
    assert checkpoints == ['post_place_explore:wrist_lidar_current_0_15']


def test_partial_wrist_observation_needs_more_measured_evidence(monkeypatch):
    import luggage_planning.joint_operation.post_place_explore as module
    explorer, checkpoints = _carry_fallback_explorer(monkeypatch)
    explorer.max_views = 2
    explorer.ports.joints = lambda: NS(positions=(.8, 0., 0., 0., 0., 0.), stamp_ns=1)

    def mask(points, container, pose):
        limit = 140 if pose.translation[2] == .8 else len(points)
        return [i < limit for i in range(len(points))]

    monkeypatch.setattr(module, 'projected_missing_mask_lidar', mask)
    attempts = []
    def connect(snapshot, start, goal, **kw):
        attempts.append(kw['request_id'])
        return NS(reason="NO_CONNECTION", success=len(attempts) > 1, positions=(start, goal), constraint_spans=())

    explorer.connection.connect = connect
    def capture(count):
        return NS(source=source(11), accepted=False,
                  matched=count, missing=475-count)

    # First view misses its connection. Only actual views consume the limit.
    initial = capture(35)
    explorer.ports.capture = snapshots(capture(160), capture(250))
    with pytest.raises(ValueError, match='BOUNDED_POST_PLACE_VIEWS_EXHAUSTED'):
        explorer.observe(initial, 2)
    assert len(checkpoints) == 2
    assert 'wrist_lidar_current' in checkpoints[0]
    assert 'interior_probe' in checkpoints[1]
    assert explorer.ports.last_release_coverage['matched_columns'] == 250


@pytest.mark.parametrize('reason', ['DEADLINE', 'STATE_CHECK_CAP'])
def test_per_candidate_connection_deadline_refuses_candidate_and_continues(monkeypatch, reason):
    explorer, checkpoints = _carry_fallback_explorer(monkeypatch)
    refusals = []
    orig_record = explorer.record
    def capture_record(name, data):
        orig_record(name, data)
        if name == 'explore_candidate_refused.json':
            refusals.append(json.loads(data))
    explorer.record = capture_record
    calls = []
    def connect(snapshot, start, goal, **kw):
        calls.append(kw['request_id'])
        if len(calls) == 1:
            return NS(complete=False, success=False, reason=reason, positions=(), constraint_spans=())
        return NS(complete=True, success=True, reason='CHECKED_GEOMETRIC_CONNECTION',
                  positions=(start, goal), constraint_spans=())
    explorer.connection.connect = connect
    initial = NS(source=source(5), accepted=False, matched=35, missing=440)
    accepted = NS(source=source(11), accepted=True, matched=400, missing=75)
    explorer.ports.capture = snapshots(accepted)
    assert explorer.observe(initial, 2) is accepted
    assert len(calls) == 2
    assert refusals == [dict(request_id='operation:explore:carry_lidar_0', reason=reason, minimum_m=None)]
    assert checkpoints == ['post_place_explore:carry_lidar_1']


@pytest.mark.parametrize('reason', ['INVALID_QUERY', 'PATH_CONSTRAINT'])
def test_unconstrained_connection_contract_errors_still_fail_closed(monkeypatch, reason):
    explorer, _ = _carry_fallback_explorer(monkeypatch)
    explorer.connection.connect = lambda *a, **kw: NS(
        complete=False, success=False, reason=reason, positions=(), constraint_spans=())
    initial = NS(source=source(5), accepted=False, matched=35, missing=440)
    with pytest.raises(ValueError, match=reason):
        explorer.observe(initial, 2)


def test_per_seed_ik_deadline_cap_refuses_seed_and_continues(monkeypatch):
    explorer, checkpoints = _carry_fallback_explorer(monkeypatch)
    refusals = []
    orig_record = explorer.record
    def capture_record(name, data):
        orig_record(name, data)
        if name == 'explore_candidate_refused.json':
            refusals.append(json.loads(data))
    explorer.record = capture_record
    calls = []
    def refine(*args, request_id='', **kwargs):
        calls.append(request_id)
        if len(calls) == 1:
            return NS(complete=False, success=False, reason='DEADLINE_OR_CHECK_CAP', joints=())
        return NS(complete=True, success=True, reason='EXACT_TARGET_CHECKED', joints=(.01, 0., 0., 0., 0., 0.))
    explorer.ik.refine = refine
    initial = NS(source=source(5), accepted=False, matched=35, missing=440)
    accepted = NS(source=source(11), accepted=True, matched=400, missing=75)
    explorer.ports.capture = snapshots(accepted)
    assert explorer.observe(initial, 2) is accepted
    assert len(calls) == 2
    assert refusals == [dict(request_id='operation:explore:carry_lidar_0', reason='DEADLINE_OR_CHECK_CAP', minimum_m=None)]
    assert checkpoints == ['post_place_explore:carry_lidar_0']


def test_operation_deadline_still_fails_closed_after_candidate_deadline(monkeypatch):
    import luggage_planning.joint_operation.post_place_explore as module
    explorer, checkpoints = _carry_fallback_explorer(monkeypatch)
    now = [0.]
    monkeypatch.setattr(module.time, 'monotonic', lambda: now[0])
    explorer.ports.deadline = 5.
    def connect(snapshot, start, goal, **kw):
        now[0] = 5.1
        return NS(complete=False, success=False, reason='DEADLINE', positions=(), constraint_spans=())
    explorer.connection.connect = connect
    initial = NS(source=source(5), accepted=False, matched=35, missing=440)
    with pytest.raises(ValueError, match='POST_PLACE_DEADLINE'):
        explorer.observe(initial, 2)
    assert not checkpoints


@pytest.mark.parametrize('stage,reason', [
    ('connection', 'CONNECTION_BACKEND_UNAVAILABLE'),
    ('ik', 'IK_IDENTITY_MISMATCH'),
])
def test_explore_backend_faults_still_fail_closed(monkeypatch, stage, reason):
    explorer, checkpoints = _carry_fallback_explorer(monkeypatch)
    if stage == 'connection':
        explorer.connection.connect = lambda *a, **k: NS(
            complete=False, success=False, reason=reason, positions=(), constraint_spans=())
    else:
        explorer.ik.refine = lambda *a, **k: NS(complete=False, success=False, reason=reason, joints=())
    initial = NS(source=source(5), accepted=False, matched=35, missing=440)
    with pytest.raises(ValueError, match=reason):
        explorer.observe(initial, 2)
    assert not checkpoints


def test_scanner_diversity_requires_separation_from_every_measured_pose():
    from scipy.spatial.transform import Rotation
    from luggage_planning.joint_operation.post_place_explore import is_distinct_scanner_pose

    def pose(x=0., y=0., degrees=0., sign=1):
        q = Rotation.from_euler('z', degrees, degrees=True).as_quat()
        return Transform((x, y, 0.), tuple(sign*q))

    measured = [pose(), pose(1.)]
    assert is_distinct_scanner_pose(pose(), [])
    assert not is_distinct_scanner_pose(pose(.0606, degrees=3.78, sign=-1), measured)
    assert not is_distinct_scanner_pose(pose(.0971, degrees=6.05), measured)
    assert not is_distinct_scanner_pose(pose(1., degrees=359.), measured)
    assert is_distinct_scanner_pose(pose(.12, .1), measured)
    assert is_distinct_scanner_pose(pose(.15), measured)
    assert is_distinct_scanner_pose(pose(degrees=15., sign=-1), measured)


@pytest.mark.parametrize('wrist_x,roll_limit,second_view', [
    (2., .6, 'interior_probe'),
    (0., .6, 'wrist_lidar_current_0_-15'),
    (0., 3.2, 'wrist_lidar_0_0_-90'),
])
def test_full_cone_wrist_cannot_starve_interior_probe(monkeypatch, wrist_x, roll_limit, second_view):
    import luggage_planning.joint_operation.post_place_explore as module

    explorer, checkpoints = _carry_fallback_explorer(monkeypatch)
    ports = explorer.ports
    current = NS(positions=(0.,)*6, stamp_ns=1)
    ports.joints = lambda: current
    ports.plan.legs[3].knots = [current]
    # The wider roll limit also admits competing carry-seeded wrist turns.
    ports.model.urdf.joints[module.OPERATION_JOINTS[4]] = dict(lower=-.6, upper=.6)
    ports.model.urdf.joints[module.OPERATION_JOINTS[5]] = dict(lower=-roll_limit, upper=roll_limit)

    def tcp(q, path):
        pose = np.eye(4)
        pose[:3, :3] = module.Rotation.from_euler('z', q[-1]).as_matrix()
        pose[:3, 3] = (wrist_x, 0., 1.)
        return pose

    ports.model.urdf.tcp = tcp
    monkeypatch.setattr(module, 'projected_missing_mask_lidar',
                        lambda points, *args: np.ones(len(points), dtype=bool))
    rankings = []
    explorer.record = lambda name, data: (
        rankings.append(json.loads(data)) if name == 'explore_view_ranking.json' else None)
    ports.capture = snapshots(NS(source=source(11), accepted=False, matched=150, missing=325),
                              NS(source=source(12), accepted=False, matched=159, missing=316),
                              NS(source=source(13), accepted=True, matched=300, missing=175))
    explorer.observe(NS(source=source(5), accepted=False, matched=35, missing=440), 2)
    assert checkpoints[:2] == ['post_place_explore:carry_lidar_0', 'post_place_explore:' + second_view]
    assert len(checkpoints) == 3 and 'post_place_explore:interior_probe' in checkpoints
    wrist = next(row for row in rankings[1] if row['name'].startswith('wrist_lidar_current_'))
    assert wrist['camera_distance_m'] == 0.
    assert wrist['projected_missing_columns'] == rankings[1][0]['projected_missing_columns'] == 325
    assert wrist['score'] == pytest.approx(325 * .5 / np.hypot(wrist_x, .5))
    if wrist_x == 0.:
        assert all(row['name'].startswith('interior_') for row in rankings[2])


@pytest.mark.parametrize('total,matched,steep,other,expected', [
    (540, 45, 270, 306, 'interior_other'),  # 279 needed.
    (540, 45, 270, 279, 'interior_other'),
    (540, 45, 270, 278, 'interior_probe'),  # Both fall short.
    (540, 234, 270, 306, 'interior_probe'),  # Both suffice on frozen W2 R09.
    (560, 3, 317, 557, 'interior_other'),  # W2 R04 fallback needs 333.
    (562, 5, 332, 333, 'interior_other'),  # Round 332.2 up.
])
def test_last_view_prefers_full_deficit_then_falls_back_to_incidence(
        monkeypatch, total, matched, steep, other, expected):
    import luggage_planning.joint_operation.post_place_explore as module

    explorer, checkpoints = _carry_fallback_explorer(monkeypatch, expected_columns=total)
    explorer.max_views = 2

    def projection(targets, container, scanner, highest):
        z = scanner.translation[2]
        if z == 1.5:
            return steep, 256.
        if z == 2.5:
            return other, 187.
        return (1, 1.) if z > highest else (0, 0.)

    monkeypatch.setattr(module, '_lidar_projection', projection)
    short = NS(source=source(11), accepted=False, matched=matched, missing=total-matched)
    done = NS(source=source(12), accepted=True, matched=400, missing=total-400)
    explorer.ports.capture = snapshots(short, done)
    assert explorer.observe(NS(source=source(5), accepted=False, matched=0, missing=total), 2) is done
    assert checkpoints == ['post_place_explore:carry_lidar_0', 'post_place_explore:' + expected]


def test_required_columns_match_release_ratio_at_rounding_boundary():
    from luggage_planning.joint_operation.post_place_explore import _required_additional_columns

    assert _required_additional_columns(600, 0, .81) == 486
    assert _required_additional_columns(600, 485, .81) == 1
    assert _required_additional_columns(600, 486, .81) == 0
    assert _required_additional_columns(600, 0, np.nextafter(.81, 1.)) == 487


def test_final_probe_with_486_of_600_columns_meets_81_percent(monkeypatch):
    import luggage_planning.joint_operation.post_place_explore as module

    explorer, checkpoints = _carry_fallback_explorer(
        monkeypatch, expected_columns=600, min_observed_ratio=.81)
    explorer.max_views = 1

    def projection(targets, container, scanner, highest):
        return {1.5: (442, 420.), 2.5: (486, 350.)}.get(scanner.translation[2], (1, 1.))

    monkeypatch.setattr(module, '_lidar_projection', projection)
    initial = NS(source=source(5), accepted=False, matched=0, missing=600)
    done = NS(source=source(11), accepted=True, matched=486, missing=114)
    explorer.ports.capture = snapshots(done)
    assert explorer.observe(initial, 2) is done
    assert checkpoints == ['post_place_explore:interior_other']


def test_lidar_incidence_uses_only_visible_columns_in_container_frame():
    import luggage_planning.joint_operation.post_place_explore as module

    container = Transform((-1., 2., .53), (0., 0., 1., 0.))
    horizontal = tuple(module.Rotation.from_euler('y', np.pi/2).as_quat())
    scanner = container.compose(Transform((0., 0., 2.), horizontal))
    # The third point is outside the cone. The second is shallow but can
    # still contribute when the observer has no steeper history.
    targets = [(0., 0., 1.), (0., 3., 1.), (-3., 0., 1.)]
    count, score = module._lidar_projection(targets, container, scanner, 1.)
    assert count == 2 and score == pytest.approx(1. + 1./np.sqrt(10.))
    assert module._lidar_projection(targets, container, scanner, 2.) == (0, 0.)


def test_high_top_rechecks_raised_interior_geometry_with_scanner_offset(monkeypatch):
    import luggage_planning.joint_operation.post_place_explore as module

    identity = Transform((0., 0., 0.), (0., 0., 0., 1.))
    base = Transform((0., 0., .86), identity.quaternion_xyzw)
    lidar = Transform((0., 0., -.1), identity.quaternion_xyzw)
    ports = NS(container=identity, last_release_coverage=dict(
        missing_points_container=[(0., 0., 1.27)], nominal_missing_max_z_container=1.30))
    heights = []

    def probes(config, camera_z=.52):
        heights.append(camera_z)
        return [dict(camera_xyz=(0., 0., camera_z), valid_geometry=valid) for valid in (True, False)]

    monkeypatch.setattr(module, 'generate_interior_downward_views', probes)
    monkeypatch.setattr(module, 'container_opening_dimensions', lambda config: (1., 1.4))
    views = module._interior_views({}, ports, base, identity, lidar)
    assert heights == pytest.approx([.52, .87])
    assert len(views) == 1 and views[0]['camera_xyz'][2] == pytest.approx(.87)


@pytest.mark.parametrize('centre,nominal_top,reachable', [
    ((-.369, .062, 1.274), 1.30, ['00', '01']),  # W2 R03, lifted 02 needs 1.597 m.
    ((-.437, .071, 1.273), 1.30, ['00', '01']),  # W2 R10, lifted 02 needs 1.605 m.
    ((-.504, -.246, 1.026), 1.04, ['00', '01', '02']),  # W2 R04, original height.
])
def test_probe_beyond_s20_wrist_reach_never_calls_ik(monkeypatch, centre, nominal_top, reachable):
    from pathlib import Path
    from ament_index_python.packages import get_package_share_directory
    from luggage_description.scene_tf_config_utils import origin_in_world
    from luggage_planning.joint_operation import post_place_explore as module
    from luggage_planning.motion.offline_ik import load_urdf

    # Use the deployed camera mount and frozen missing-footprint centres.
    scene = Path(get_package_share_directory('luggage_description'))/'config/scene_tf_deploy_update.yaml'
    urdf = load_urdf(scene_tf_config=str(scene))
    explorer, _ = _carry_fallback_explorer(monkeypatch, real_probes=True)
    explorer.config = module.load_scene_tf_config(str(scene))
    ports = explorer.ports
    ports.model = NS(urdf=urdf, path=urdf.path_to('suction_contact_frame'),
                     position_tolerance_m=.002, orientation_tolerance_rad=.02)
    xyz, rpy = origin_in_world(explorer.config)
    ports.container = Transform(xyz, module.Rotation.from_euler('xyz', rpy).as_quat())
    ports.last_release_coverage = dict(expected_columns=1, matched_columns=0, min_observed_ratio=.6,
        missing_points_container=[centre], nominal_missing_max_z_container=nominal_top)
    ports.observed_target = lambda captured: (False, 1)
    monkeypatch.setattr(module, '_lidar_proposals', lambda *a, **kw: ([], []))
    attempts = []

    def refuse(snapshot, target, seed, *, request_id, **kw):
        attempts.append(request_id.split(':')[-1])
        return NS(success=False, complete=True, reason='NO_VALID_IK')

    explorer.ik.refine = refuse
    with pytest.raises(ValueError, match='BOUNDED_POST_PLACE_VIEWS_EXHAUSTED'):
        explorer.observe(NS(source=source(5)), 2)
    assert sorted(attempts) == ['interior_probe_' + suffix for suffix in reachable for _ in range(2)]


@pytest.mark.parametrize('local_count', [30, 6])
def test_settled_carry_shortfall_ranks_both_wrist_families_and_distinct_carries(
        monkeypatch, local_count):
    import luggage_planning.joint_operation.post_place_explore as module
    explorer, checkpoints = _carry_fallback_explorer(monkeypatch)
    ports = explorer.ports
    # Start exactly at the first proposal. The measured settlement differs
    # from the commanded view and rules out knot 1, but leaves knot 2.
    knots = [NS(positions=(z,) + (0.,)*5) for z in (.9, 1.11, 1.38)]
    ports.plan.legs[3].knots = knots
    measured = NS(positions=knots[0].positions, stamp_ns=1)
    ports.joints = lambda: measured

    def settle():
        measured.positions = (1.1,) + (0.,)*5
        return 10

    def tcp(q, path):
        pose = np.eye(4)
        pose[2, 3] = q[0]
        pose[:3, :3] = module.Rotation.from_euler('yz', q[4:]).as_matrix()
        return pose

    def mask(points, container, pose):
        z = pose.translation[2]
        if abs(pose.quaternion_xyzw[3]) < .999:
            count = local_count if z == 1.1 else 25
        else:
            count = 20 if z == .9 else 12
        return np.arange(len(points)) < count

    ports.model.urdf.tcp = tcp
    explorer.settled = settle
    monkeypatch.setattr(module, 'generate_interior_downward_views', lambda config: [])
    monkeypatch.setattr(module, 'projected_missing_mask_lidar', mask)
    records = []
    explorer.record = lambda name, data: records.append((name, json.loads(data)))
    initial = NS(source=source(5), accepted=False, matched=275, missing=200)
    short = NS(source=source(11), accepted=False, matched=275, missing=200)
    done = NS(source=source(12), accepted=True, matched=300, missing=175)
    ports.capture = snapshots(short, done)
    assert explorer.observe(initial, 2) is done
    assert len(checkpoints) == 2 and checkpoints[0].endswith('carry_lidar_0')
    observed = [r for name, r in records if name == 'explore_view_observation.json']
    assert observed[0]['world_from_lidar']['translation'] == [0., 0., 1.1]
    _, ranking = [r for name, r in records if name == 'explore_view_ranking.json']
    assert [r['projected_missing_columns'] for r in ranking] == sorted([12, 25, local_count], reverse=True)
    assert [r['name'] for r in ranking if r['name'].startswith('carry')] == ['carry_lidar_2']
    assert any(r['name'].startswith('wrist_lidar_current_') for r in ranking)
    assert checkpoints[1] == 'post_place_explore:' + ranking[0]['name']


def test_refused_wrist_preserves_next_carry_attempt_and_priority(monkeypatch):
    import luggage_planning.joint_operation.post_place_explore as module
    explorer, checkpoints = _carry_fallback_explorer(monkeypatch)
    explorer.max_views = 2
    explorer.ports.joints = lambda: NS(positions=(.8,) + (0.,)*5, stamp_ns=1)
    monkeypatch.setattr(module, 'projected_missing_mask_lidar',
                        lambda points, container, pose: np.ones(len(points), dtype=bool))
    attempts = []

    def connect(snapshot, start, goal, **kw):
        attempts.append(kw['request_id'].split(':')[-1])
        return NS(reason='NO_CONNECTION', success=len(attempts) == 3,
                  positions=(start, goal), constraint_spans=())

    explorer.connection.connect = connect
    done = NS(source=source(11), accepted=True, matched=400, missing=75)
    explorer.ports.capture = snapshots(done)
    assert explorer.observe(NS(source=source(5), accepted=False, matched=35, missing=440), 2) is done
    assert attempts[0] == 'carry_lidar_0' and attempts[1].startswith('wrist_lidar_current_')
    assert attempts[2] == 'carry_lidar_1'
    assert checkpoints == ['post_place_explore:carry_lidar_1']


@pytest.mark.parametrize('mode,frame,x', [('rgbd', 'world_from_camera', 0.),
                                         ('rgbd_lidar', 'world_from_lidar', .2)])
def test_configured_probes_use_settled_sensor_frame(monkeypatch, mode, frame, x):
    import luggage_planning.joint_operation.post_place_explore as module
    explorer, checkpoints = _carry_fallback_explorer(monkeypatch)
    identity = explorer.ports.container
    explorer.map_sources = mode
    explorer.camera_geometry = lambda: (CameraIntrinsics(100, 100, 50, 50), identity, identity)
    explorer.lidar_geometry = lambda: (identity, Transform((.2, 0., 0.), identity.quaternion_xyzw), identity)
    explorer.ports.joints = lambda: NS(positions=(1.5,) + (0.,)*5, stamp_ns=1)
    monkeypatch.setattr(module, 'camera_aimed_at_missing',
                        lambda pos, *args: Transform(pos, identity.quaternion_xyzw))
    monkeypatch.setattr(module, 'projected_missing_mask_lidar', lambda *args: np.array([True]))
    monkeypatch.setattr(module, 'projected_missing_mask_camera', lambda *args: np.array([True]))
    monkeypatch.setattr(module, 'projected_missing_columns', lambda *args: 1)
    monkeypatch.setattr(module, 'generate_interior_downward_views', lambda cfg: [
        dict(name=name, valid_geometry=True, camera_xyz=(0., 0., z), orientation_quat=identity.quaternion_xyzw)
        for name, z in [('first', 1.5), ('duplicate', 1.51), ('distinct', 2.)]])
    observations = []
    explorer.record = lambda name, data: (
        observations.append(json.loads(data)) if name == 'explore_view_observation.json' else None)
    done = NS(source=source(12), accepted=True, matched=300, missing=175)
    explorer.ports.capture = snapshots(NS(source=source(11), accepted=False, matched=275, missing=200), done)
    assert explorer.observe(NS(source=source(5), accepted=False, matched=275, missing=200), 2) is done
    assert observations[0][frame]['translation'] == [x, 0., 1.5]
    assert checkpoints == ['post_place_explore:first', 'post_place_explore:distinct']
