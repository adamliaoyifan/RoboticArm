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
        model=NS(urdf=NS(tcp=lambda *a: np.eye(4)), path=()),
        plan=NS(identity=NS(request_id='op'), legs=[NS(knots=[NS(positions=(0.,)*6)])]*4),
    )
    def target(captured):
        ports.last_release_coverage = dict(
            accepted=captured.accepted, expected_columns=1,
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
