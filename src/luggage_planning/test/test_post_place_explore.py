"""Post-view adoption requires new source acquisition, not predicted FOV gain."""
from types import SimpleNamespace as NS
import time
import numpy as np
import pytest
from luggage_planning.joint_operation.post_place_explore import PostPlaceExplorer
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.geometry.interior_view_scorer import CameraIntrinsics


@pytest.mark.parametrize('policy', ['legacy_sides', 'top_fresh'])
@pytest.mark.parametrize('fresh,side_pending',[(True,False),(False,False),(True,True),(False,True)])
def test_new_view_must_integrate_after_settle_and_release(monkeypatch,fresh,side_pending,policy):
    import luggage_planning.joint_operation.post_place_explore as module
    initial=NS(source=NS(last_integrated_stamp_ns=5),accepted=side_pending and policy=='legacy_sides')
    stale=NS(source=NS(last_integrated_stamp_ns=9),accepted=True)
    latest=NS(source=NS(last_integrated_stamp_ns=11),accepted=True)
    captures=iter([initial,stale,latest if fresh else stale,stale])
    identity=Transform((0.,0.,0.),(0.,0.,0.,1.));records=[];motion=[]
    ports=NS(released=True,release_stamp_ns=1,deadline=time.monotonic()+10,cancelled=lambda:False,
        container=identity,revision='scene',snapshot=object(),
        joints=lambda:NS(positions=(0.,)*6,stamp_ns=1),capture=lambda:next(captures),
        model=NS(urdf=NS(tcp=lambda *a:np.eye(4)),path=()),
        plan=NS(identity=NS(request_id='operation'),legs=[NS(knots=[NS(positions=(0.,)*6)])]*4))
    def target(captured):
        ports.last_release_coverage=dict(accepted=captured.accepted,expected_columns=1,
            matched_columns=int(captured.accepted),missing_points_container=[] if captured.accepted else [(0.,0.,1.)])
        return captured.accepted,1
    ports.observed_target=target
    explorer=object.__new__(PostPlaceExplorer);explorer.ports=ports;explorer.config={}
    explorer.completion_policy=policy;explorer.max_views=3 if policy=='top_fresh' and fresh else 1;explorer.velocity_scale=.2;explorer.acceleration_scale=.1
    explorer.camera_geometry=lambda:(CameraIntrinsics(100,100,50,50),identity,identity)
    explorer.side_samples=lambda captured:((np.array([[0.,0.,1.]]),np.array([[0.,0.,1.]]))
        if side_pending else (np.empty((0,3)),np.empty((0,3))))
    explorer.ik=NS(refine=lambda *a,**k:NS(success=True,joints=(.01,0.,0.,0.,0.,0.)))
    explorer.connection=NS(connect=lambda *a,**k:NS(success=True,constraint_spans=(),positions=((0.,)*6,(.01,0.,0.,0.,0.,0.))))
    explorer.checkpoint=lambda stage:None;explorer.settled=lambda:10
    explorer.record=lambda name,data:records.append(name)
    explorer.move=lambda leg,spans:motion.append(leg) or True
    monkeypatch.setattr(module.time,'monotonic',lambda:0.)
    monkeypatch.setattr(module,'generate_interior_downward_views',lambda config:[dict(
        name='one',valid_geometry=True,camera_xyz=(0.,0.,2.),orientation_quat=(1.,0.,0.,0.))])
    if fresh:assert explorer.observe(initial,2) is latest
    else:
        with pytest.raises(ValueError,match='BOUNDED_POST_PLACE_VIEWS_EXHAUSTED'):explorer.observe(initial,2)
    assert len(motion)==1 and motion[0].name=='post_place_explore'
    assert records.count('explore_view_observation.json')==(1 if fresh else 0)


def test_lidar_only_post_place_explore_scores_without_camera_info(monkeypatch):
    from scipy.spatial.transform import Rotation
    import luggage_planning.joint_operation.post_place_explore as module

    initial = NS(source=NS(last_integrated_stamp_ns=5), accepted=False)
    latest = NS(source=NS(last_integrated_stamp_ns=11), accepted=True)
    captures = iter([initial, latest])
    identity = Transform((0., 0., 0.), (0., 0., 0., 1.))
    # Rotate livox +Z horizontally toward +X so downward points (along -Z_world)
    # sit near 0 deg elevation (inside Mid-360S [-7, +52] deg cone).
    q_cam_to_lidar = tuple(Rotation.from_euler('xyz', [0., np.pi/2, 0.]).as_quat())
    tool_from_lidar = Transform((0., 0., 0.), q_cam_to_lidar)
    records, motion = [], []
    ports = NS(
        released=True, release_stamp_ns=1, deadline=time.monotonic() + 10,
        cancelled=lambda: False, container=identity, revision='scene', snapshot=object(),
        joints=lambda: NS(positions=(0.,)*6, stamp_ns=1), capture=lambda: next(captures),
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
    explorer.side_samples = lambda captured: (np.empty((0, 3)), np.empty((0, 3)))
    explorer.ik = NS(refine=lambda *a, **k: NS(success=True, joints=(.01, 0., 0., 0., 0., 0.)))
    explorer.connection = NS(connect=lambda *a, **k: NS(success=True, constraint_spans=(), positions=((0.,)*6, (.01, 0., 0., 0., 0., 0.))))
    explorer.checkpoint = lambda stage: None
    explorer.settled = lambda: 10
    explorer.record = lambda name, data: records.append(name)
    explorer.move = lambda leg, spans: motion.append(leg) or True
    monkeypatch.setattr(module.time, 'monotonic', lambda: 0.)
    monkeypatch.setattr(module, 'generate_interior_downward_views', lambda config: [dict(
        name='lidar_view', valid_geometry=True, camera_xyz=(0., 0., 2.), orientation_quat=(1., 0., 0., 0.))])
    assert explorer.observe(initial, 2) is latest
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
    count, name, camera, seed = views[0]
    assert (count, name, camera.translation[2], seed) == (1, 'carry_lidar_2', 1.1, knots[2].positions)
    assert not explore.carry_lidar_views(ports, [], identity, identity, set())


def _carry_fallback_explorer(monkeypatch, *, ik_fails_carry_names=()):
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
    records, motion, checkpoints = [], [], []
    ports = NS(
        released=True, release_stamp_ns=1, deadline=time.monotonic() + 10,
        cancelled=lambda: False, container=identity, revision='scene', snapshot=object(),
        joints=lambda: NS(positions=(0.,) * 6, stamp_ns=1), capture=None,
        model=NS(urdf=NS(joints={j:dict(lower=-6.,upper=6.) for j in module.OPERATION_JOINTS},tcp=tcp), path=()),
        plan=NS(identity=NS(request_id='operation'), legs=[None, None, None, NS(knots=knots)]),
    )

    def target(captured):
        ports.last_release_coverage = dict(
            accepted=captured.accepted, min_observed_ratio=.6, expected_columns=475,
            matched_columns=captured.matched,
            missing_points_container=[(0., 0., .5)] * captured.missing)
        return captured.accepted, 1

    def mask(points, container, pose):
        if pose.translation[2] >= 1.5:
            return [True] * len(points)
        return [i == 0 for i in range(len(points))]

    def refine(*args, request_id='', **kwargs):
        return NS(success=not any(n in request_id for n in ik_fails_carry_names),
                  joints=(.01, 0., 0., 0., 0., 0.))

    ports.observed_target = target
    explorer = object.__new__(PostPlaceExplorer)
    explorer.ports, explorer.config = ports, {}
    explorer.completion_policy = 'top_fresh'
    explorer.map_sources = 'lidar'
    explorer.lidar_frame = 'livox_frame'
    explorer.max_views, explorer.velocity_scale, explorer.acceleration_scale = 3, .2, .1
    explorer.lidar_geometry = lambda: (identity, identity, identity)
    explorer.ik = NS(refine=refine)
    explorer.connection = NS(connect=lambda *a, **k: NS(success=True, constraint_spans=(),
        positions=((0.,) * 6, (.01, 0., 0., 0., 0., 0.))))
    explorer.checkpoint = lambda stage: checkpoints.append(stage)
    explorer.settled = lambda: 10
    explorer.record = lambda name, data: records.append(name)
    explorer.move = lambda leg, spans: motion.append(leg) or True
    monkeypatch.setattr(module.time, 'monotonic', lambda: 0.)
    monkeypatch.setattr(module, 'projected_missing_mask_lidar', mask)
    monkeypatch.setattr(module, 'generate_interior_downward_views', lambda config: [
        dict(name='interior_probe', valid_geometry=True, camera_xyz=(0., 0., 1.5),
             orientation_quat=(1., 0., 0., 0.)),
        dict(name='interior_other', valid_geometry=True, camera_xyz=(0., 0., 2.5),
             orientation_quat=(1., 0., 0., 0.))])
    return explorer, checkpoints


def test_configured_views_resume_after_a_measured_carry_view(monkeypatch):
    # Base ranking: carry veto holds even though the probe projects all
    # missing columns and the carry knot projects one. Once a carry view has
    # executed, the veto must not force another near-empty carry view over a
    # full-projection configured view.
    explorer, checkpoints = _carry_fallback_explorer(monkeypatch)
    def cap(m, n):
        return NS(source=NS(last_integrated_stamp_ns=11), accepted=False, matched=m, missing=n)
    explorer.ports.capture = iter([cap(35, 440), cap(120, 355), cap(35, 440),
                                   cap(174, 301), cap(35, 440), cap(174, 301)]).__next__
    with pytest.raises(ValueError, match='BOUNDED_POST_PLACE_VIEWS_EXHAUSTED'):
        explorer.observe(NS(source=NS(last_integrated_stamp_ns=5), accepted=False, matched=35, missing=440), 2)
    assert checkpoints == ['post_place_explore:carry_lidar_0',
                           'post_place_explore:interior_probe',
                           'post_place_explore:interior_other']


def test_carry_priority_survives_a_failed_carry_attempt(monkeypatch):
    # A carry pose that fails IK has not been measured, so the from-above
    # preference stays until some carry view executes.
    explorer, checkpoints = _carry_fallback_explorer(monkeypatch,
                                                     ik_fails_carry_names=('carry_lidar_0',))
    def cap(m, n):
        return NS(source=NS(last_integrated_stamp_ns=11), accepted=False, matched=m, missing=n)
    explorer.ports.capture = iter([cap(35, 440), cap(35, 440), cap(120, 355), cap(35, 440),
                                   cap(174, 301), cap(35, 440), cap(174, 301)]).__next__
    with pytest.raises(ValueError, match='BOUNDED_POST_PLACE_VIEWS_EXHAUSTED'):
        explorer.observe(NS(source=NS(last_integrated_stamp_ns=5), accepted=False, matched=35, missing=440), 2)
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
    count, name, _, seed = propose()
    assert count == 1 and seed[4] == pytest.approx(np.pi/4)
    assert propose({name}) is None
    assert propose(z=1.) is None
    limits[module.OPERATION_JOINTS[4]]['upper'] = .5
    assert propose() is None


@pytest.mark.parametrize('carry_visible', [1, 475])
def test_blocked_carry_connection_tries_a_short_turn_from_measured_joints(monkeypatch, carry_visible):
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
        # A local turn can meet the threshold even when another unreachable
        # carry pose projects more columns.
        x, _, z = pose.translation
        count = carry_visible if z != measured[0] else 0
        if z == measured[0] and abs(x - np.pi / 12) < 1e-8:
            count = 285
        return [i < count for i in range(len(points))]

    ports.model.urdf.tcp = tcp
    monkeypatch.setattr(module, 'projected_missing_mask_lidar', mask)
    starts = []
    explorer.ik.refine = lambda snapshot, target, seed, **kw: NS(success=True, joints=seed)
    def connect(snapshot, start, goal, **kw):
        starts.append((start, goal))
        return NS(success=len(starts) > 1, positions=(start, goal), constraint_spans=())

    explorer.connection.connect = connect
    initial = NS(source=NS(last_integrated_stamp_ns=5), accepted=False, matched=0, missing=475)
    accepted = NS(source=NS(last_integrated_stamp_ns=11), accepted=True, matched=400, missing=75)
    ports.capture = iter([initial, initial, accepted]).__next__
    assert explorer.observe(initial, 2) is accepted
    assert len(starts) == 2
    assert starts[1][0] == measured
    assert starts[1][1] == pytest.approx((*measured[:5], measured[5] + np.pi/12))
    assert checkpoints == ['post_place_explore:wrist_lidar_current_0_15']
