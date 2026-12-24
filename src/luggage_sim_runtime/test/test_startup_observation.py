"""Whole-goal startup controls: intent, frames, unknown guard and refusal."""
from pathlib import Path
import hashlib
from types import SimpleNamespace as NS

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from luggage_sim_runtime.startup_observation import initial_view_names, unknown_interior_scene, APERTURE_VIEW, aperture_camera_pose
from luggage_description.scene_tf_config_utils import load_scene_tf_config, world_transform
from test_joint_operation_observer import configuration
from test_operation_sim_driver import driver_module


@pytest.mark.parametrize('policy,explicit,extra,expected',[
    ('declared-empty',None,{},()),
    ('observed-only',None,{},(APERTURE_VIEW,)),
    ('observed-only',None,{'measured_view':{}},('measured_view',)),
    ('observed-only',' a, b ',{},('a','b')),
])
def test_view_selection_has_no_pickup_as_implicit_uld_view(policy,explicit,extra,expected):
    assert initial_view_names(NS(map_initialization=policy,views=explicit),extra)==expected


@pytest.mark.parametrize('explicit',['','a,a','a,b,c,d'])
def test_invalid_observed_sequence_refuses_before_motion(explicit):
    with pytest.raises(ValueError):
        initial_view_names(NS(map_initialization='observed-only',views=explicit),{})


def setup_launch(tmp_path):
    _, geometry, config=configuration(tmp_path,size=(1.49,1.97,1.48),floor=.53)
    scene=Path(__file__).parents[2]/'luggage_description/config/scene_tf_deploy_update.yaml'
    poses=tmp_path/'poses.yaml'
    poses.write_text('poses:\n  portal_observe_sim:\n    valid: true\n    values: [0, 0, 0, 0, 0, 0]\n')
    # Small explicit six-revolute launch model for real goal-boundary controls.
    links = '<link name="world"/>'
    joints = ''
    parent = 'world'
    for index in range(1, 7):
        child = 'camera_depth_optical_frame' if index == 6 else 'arm' + str(index)
        links += f'<link name="{child}"/>'
        joints += (f'<joint name="elfin_joint{index}" type="revolute">'
                   f'<parent link="{parent}"/><child link="{child}"/>'
                   '<origin xyz=".1 0 0"/><axis xyz="0 0 1"/>'
                   '<limit lower="-6.28" upper="6.28" effort="100" velocity="1"/></joint>')
        parent = child
    xml = '<robot name="view_fixture">' + links + joints + '</robot>'
    semantic = '<robot name="view_fixture"/>'
    (tmp_path/'robot.urdf').write_text(xml)
    (tmp_path/'robot.srdf').write_text(semantic)
    return dict(model_sha256=hashlib.sha256((xml+semantic).encode()).hexdigest(),
        map_owner=dict(geometry_file=str(geometry),config_file=str(config)),
        resolved=dict(scene_tf_config=str(scene),robot_poses_config=str(poses)))


def test_guard_encloses_entire_owner_domain_in_active_world_frame(tmp_path):
    launch=setup_launch(tmp_path)
    scene=unknown_interior_scene(launch)
    obstacle,=scene.world.collision_objects
    assert scene.is_diff and scene.robot_state.is_diff
    assert obstacle.header.frame_id=='world'
    assert tuple(obstacle.primitives[0].dimensions)==pytest.approx((1.49,1.97,1.48))
    xyz,rpy=world_transform(load_scene_tf_config(launch['resolved']['scene_tf_config']),'container_link')
    pose=obstacle.primitive_poses[0]
    actual=np.array([pose.position.x,pose.position.y,pose.position.z])
    assert np.linalg.norm(actual-(Rotation.from_euler('xyz',rpy).apply([0,0,1.27])+xyz))<1e-10
    # The active cell includes translation and yaw; container floor is not world Z.
    assert np.linalg.norm(actual-np.array([0.,0.,1.27]))>.1


@pytest.mark.parametrize('code',[1,-1])
def test_actual_movegroup_goal_protects_unknown_before_motion_and_preserves_refusal(tmp_path,monkeypatch,code):
    module=driver_module()
    monkeypatch.setattr(module.time,'sleep',lambda _:None)
    terminal=module.MoveGroup.Impl.GetResultService.Response(status=4 if code==1 else 6)
    terminal.result.error_code.val=code
    goals=[]
    probe=NS(launch=setup_launch(tmp_path),extra_views={},images={},joint=None,move='move',
        read_scene=lambda _:None,record=lambda *args:None,
        action=lambda client,goal,*args,**kw:(goals.append(goal) or terminal),
        map_session=NS(validity=lambda **kw:NS(last_integrated_stamp_ns=1)))
    if code==1:
        module.OperationSimDriver.observe_pose(probe,'portal_observe_sim',protect_unknown_interior=True)
    else:
        with pytest.raises(RuntimeError,match='OBSERVE_MOVEIT'):
            module.OperationSimDriver.observe_pose(probe,'portal_observe_sim',protect_unknown_interior=True)
    assert len(goals)==1
    assert goals[0].planning_options.planning_scene_diff.world.collision_objects[0].id==\
        'diagnostic-startup-unknown-interior'


def camera_info():
    from sensor_msgs.msg import CameraInfo
    info=CameraInfo(width=640,height=480)
    info.k=[400.,0.,300.,0.,400.,220.,0.,0.,1.]
    return info


def test_default_camera_pose_aims_at_real_asymmetric_opening(tmp_path):
    from luggage_description.scene_tf_config_utils import container_opening_aperture_corners_in_container
    launch=setup_launch(tmp_path)
    pose=aperture_camera_pose(launch,camera_info()).pose
    position=np.array([pose.position.x,pose.position.y,pose.position.z])
    rotation=Rotation.from_quat([pose.orientation.x,pose.orientation.y,pose.orientation.z,pose.orientation.w])
    config=load_scene_tf_config(launch['resolved']['scene_tf_config'])
    xyz,rpy=world_transform(config,'container_link')
    container_rotation=Rotation.from_euler('xyz',rpy)
    corners=container_rotation.apply(container_opening_aperture_corners_in_container(config))+xyz
    delta=corners.mean(axis=0)-position
    assert np.dot(rotation.apply([0,0,1]),delta/np.linalg.norm(delta))>1.-1e-10
    camera_corners=rotation.inv().apply(corners-position)
    info=camera_info()
    u=camera_corners[:,0]/camera_corners[:,2]*info.k[0]+info.k[2]
    v=camera_corners[:,1]/camera_corners[:,2]*info.k[4]+info.k[5]
    assert np.all(camera_corners[:,2]>0)
    assert min(u)>-1e-8 and max(u)<info.width+1e-8
    assert min(v)>-1e-8 and max(v)<info.height+1e-8
    position_container=container_rotation.inv().apply(position-xyz)
    assert position_container[0]<-.745


@pytest.mark.parametrize('code',[1,-31])
def test_default_ik_uses_actual_camera_target_then_guarded_motion(tmp_path,monkeypatch,code):
    from sensor_msgs.msg import JointState
    from moveit_msgs.srv import GetPositionIK
    module=driver_module()
    monkeypatch.setattr(module.time,'sleep',lambda _:None)
    requests=[];goals=[]
    joints=JointState(name=module.JOINTS,position=[.1]*6)
    solution=GetPositionIK.Response()
    solution.error_code.val=code
    solution.solution.joint_state=joints
    terminal=module.MoveGroup.Impl.GetResultService.Response(status=4)
    terminal.result.error_code.val=1
    owner=NS(launch=setup_launch(tmp_path),args=NS(run_dir=str(tmp_path)),
        extra_views={},view_ik='ik',move='move',
        images={'info':camera_info()},joint=joints,
        record=lambda *args:None,read_scene=lambda _:None,
        call=lambda client,request,name:(requests.append(request) or solution),
        action=lambda client,goal,*args,**kwargs:(goals.append(goal) or terminal),
        map_session=NS(validity=lambda **kw:NS(last_integrated_stamp_ns=1)))
    if code==1:
        module.OperationSimDriver.observe_pose(owner,APERTURE_VIEW,protect_unknown_interior=True)
    else:
        with pytest.raises(RuntimeError,match='INITIAL_OBSERVATION_IK_REFUSED'):
            module.OperationSimDriver.observe_pose(owner,APERTURE_VIEW,protect_unknown_interior=True)
    assert len(requests)==1
    request=requests[0].ik_request
    assert request.ik_link_name=='camera_depth_optical_frame' and request.avoid_collisions
    assert request.robot_state.joint_state==joints and request.pose_stamped.header.frame_id=='world'
    assert len(goals)==int(code==1)
    if goals:
        assert goals[0].planning_options.planning_scene_diff.world.collision_objects
        assert [j.position for j in goals[0].request.goal_constraints[0].joint_constraints]==list(joints.position)


@pytest.mark.parametrize('field,value',[(0,0.),(4,float('nan')),(2,-1.)])
def test_bad_intrinsics_cannot_generate_a_startup_motion(tmp_path,field,value):
    info=camera_info();info.k[field]=value
    with pytest.raises(ValueError,match='INTRINSICS_INVALID'):
        aperture_camera_pose(setup_launch(tmp_path),info)


def test_ik_missing_robot_joints_cannot_issue_movegroup_goal(tmp_path):
    from moveit_msgs.srv import GetPositionIK
    from sensor_msgs.msg import JointState
    module=driver_module()
    reply=GetPositionIK.Response();reply.error_code.val=1
    owner=NS(launch=setup_launch(tmp_path),args=NS(run_dir=str(tmp_path)),
        extra_views={},images={'info':camera_info()},
        joint=JointState(name=module.JOINTS,position=[0.]*6),view_ik='ik',
        record=lambda *args:None,call=lambda *args:reply,read_scene=lambda _:None)
    with pytest.raises(ValueError,match='IK_JOINTS_MISSING'):
        module.OperationSimDriver.observe_pose(owner,APERTURE_VIEW,protect_unknown_interior=True)


def observation_scene():
    from geometry_msgs.msg import Point, Pose
    from moveit_msgs.msg import CollisionObject, PlanningScene
    from shape_msgs.msg import Mesh, MeshTriangle
    from luggage_planning.joint_operation.contracts import OPERATION_JOINTS

    mesh = Mesh(vertices=[Point(), Point(x=.5), Point(y=.5)],
                triangles=[MeshTriangle(vertex_indices=[0, 1, 2])])
    obj = CollisionObject(id='uld', meshes=[mesh], mesh_poses=[Pose()])
    obj.header.frame_id = 'world'
    scene = PlanningScene()
    scene.world.collision_objects = [obj]
    scene.robot_state.joint_state.name = list(reversed(OPERATION_JOINTS))
    scene.robot_state.joint_state.position = [float(i) for i in reversed(range(6))]
    return scene


@pytest.mark.parametrize('case', ['aperture', 'pickup', 'guard', 'qualified'])
def test_startup_requires_guard_and_stationary_goal(tmp_path, monkeypatch, case):
    import json
    from sensor_msgs.msg import JointState
    from trajectory_msgs.msg import JointTrajectoryPoint
    from test_operation_initialization import startup_probe
    from luggage_sim_runtime.operation_initialization import ObservedStartup, begin_initialization

    module = driver_module()
    host, _, events = startup_probe(tmp_path, monkeypatch)
    startup = ObservedStartup(begin_initialization(host))
    host.launch['resolved'] = setup_launch(tmp_path)['resolved']
    host.move, host.view_execution = 'plan', 'dispatch'
    host.extra_views, host.images = {}, {}
    host.read_scene = lambda name: NS(scene=observation_scene())
    host.static_world = NS(container_id='uld', admit=lambda scene: None)
    host.uld_guard = NS(check=lambda *args: case != 'guard')
    calls = []
    pickup = case == 'pickup'
    pose = 'portal_observe_sim' if pickup else APERTURE_VIEW
    tolerance = .01 if pickup else .001
    monkeypatch.setattr(module.rclpy, 'ok', lambda: True)
    monkeypatch.setattr(module, 'aperture_joint_values', lambda *a, **kw: [0.]*6)

    def action(client, goal, name, remaining, **kwargs):
        calls.append(client)
        if client == 'plan':
            assert goal.planning_options.plan_only
            unknown, covered = goal.planning_options.planning_scene_diff.world.collision_objects
            assert unknown.id == 'diagnostic-startup-unknown-interior'
            assert covered.id == 'uld'
            original, cover = covered.meshes
            assert original == observation_scene().world.collision_objects[0].meshes[0]
            assert cover.triangles
            assert min(p.z for p in cover.vertices) < 0 < max(p.z for p in cover.vertices)
            constraints = goal.request.goal_constraints[0].joint_constraints
            assert all(c.tolerance_above == c.tolerance_below == tolerance for c in constraints)
        else:
            delta = tolerance / 2 if case == 'qualified' else tolerance + .00001
            host.joint = JointState(name=list(reversed(module.JOINTS)), position=[delta]+[0.]*5)
        reply = module.MoveGroup.Impl.GetResultService.Response(status=4)
        reply.result.error_code.val = 1
        if client == 'plan':
            path = reply.result.planned_trajectory.joint_trajectory
            path.joint_names = module.JOINTS
            path.points = [JointTrajectoryPoint(positions=[q]*6, velocities=[0.]*6,
                                                accelerations=[0.]*6) for q in (.1, 0.)]
            path.points[-1].time_from_start.sec = 2
        return reply

    host.action = action
    def observe():
        module.OperationSimDriver.observe_pose(host, pose, protect_unknown_interior=True,
            require_uld_observation=not pickup, startup=startup)

    if case == 'guard':
        with pytest.raises(RuntimeError, match='ULD_PATH_COLLISION'):
            observe()
        assert calls == ['plan']*3 and not startup.views
        return
    if case == 'qualified':
        observe()
    else:
        with pytest.raises(RuntimeError, match='STATIONARY_JOINTS_OUT_OF_TOLERANCE'):
            observe()
        assert not startup.views and startup.pickup is None
    assert calls == ['plan', 'dispatch']
    record, = [json.loads(data) for name, data in events if name == 'startup_observation.json']
    assert record['deviation_rad'] == record['achieved_rad'] == [0.]*5+[host.joint.position[0]]
    assert record['joint_names'] == module.JOINTS
    assert record['target_rad'] == [0.]*6
    assert record['tolerance_rad'] == tolerance
    if case == 'qualified':
        assert record['last_integrated_stamp_ns'] > record['settled_stamp_ns']
        assert record['floor_support_area_m2'] == pytest.approx(.15)
    else:
        assert record['failure'] == 'STARTUP_STATIONARY_JOINTS_OUT_OF_TOLERANCE'
