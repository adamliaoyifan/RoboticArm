from types import SimpleNamespace
import pytest
from luggage_sim_runtime.operation_readiness import wait_active_controllers


def scene(objects=(),diff=False):
    return SimpleNamespace(scene=SimpleNamespace(is_diff=diff,world=SimpleNamespace(collision_objects=[
        SimpleNamespace(id=name,primitives=[object()] if shape else [],meshes=[])
        for name,shape in objects])))


def test_responsive_empty_scene_is_not_static_world_readiness():
    from luggage_sim_runtime.operation_readiness import wait_static_scene
    samples=iter([scene(),scene([('uld',True)]),scene([('uld',True),('pedestal',True)])])
    now=[0.]
    result=wait_static_scene(lambda:next(samples),{'uld','pedestal'},deadline=1.,clock=lambda:now[0],
        pause=lambda dt:now.__setitem__(0,now[0]+dt))
    assert len(result.scene.world.collision_objects)==2 and now[0]==.4


@pytest.mark.parametrize('sample',[scene(),scene([('uld',False)]),scene([('uld',True)],diff=True)])
def test_missing_geometry_or_scene_diff_cannot_authorize_motion(sample):
    from luggage_sim_runtime.operation_readiness import wait_static_scene
    now=[0.]
    with pytest.raises(TimeoutError,match='STATIC_WORLD_GEOMETRY_NOT_READY'):
        wait_static_scene(lambda:sample,{'uld'},deadline=.5,clock=lambda:now[0],
            pause=lambda dt:now.__setitem__(0,now[0]+dt))
    assert now[0]==.5


def test_static_readiness_uses_geometry_admission_not_just_object_names():
    from luggage_sim_runtime.operation_readiness import wait_static_scene
    now = [0.]
    samples = iter([scene([('uld',True),('pickup_platform',True)]),
                    scene([('uld',True),('pickup_platform',True)])])
    attempts = []
    def admit(value):
        attempts.append(value)
        if len(attempts) == 1:
            raise ValueError('STATIC_PICKUP_PLATFORM_GEOMETRY_OR_POSE_MISMATCH')
        return value
    result = wait_static_scene(lambda:next(samples), {'uld','pickup_platform'},
        deadline=1., clock=lambda:now[0], pause=lambda dt:now.__setitem__(0,now[0]+dt), admit=admit)
    assert result.scene is attempts[-1] and len(attempts) == 2 and now[0] == .2


def test_slow_successful_read_after_deadline_cannot_authorize_motion():
    from luggage_sim_runtime.operation_readiness import wait_static_scene
    now=[0.]
    def read():
        now[0]=1.1
        return scene([('uld',True)])
    with pytest.raises(TimeoutError,match='STATIC_WORLD_GEOMETRY_NOT_READY'):
        wait_static_scene(read,{'uld'},deadline=1.,clock=lambda:now[0],pause=lambda dt:None)


def test_read_timeout_can_recover_without_new_readiness_budget():
    from luggage_sim_runtime.operation_readiness import wait_static_scene
    now=[0.];calls=[]
    def read():
        calls.append(now[0])
        if len(calls)==1:
            raise TimeoutError('startup read unavailable')
        return scene([('uld',True)])
    assert wait_static_scene(read,{'uld'},deadline=1.,clock=lambda:now[0],
        pause=lambda dt:now.__setitem__(0,now[0]+dt)).scene.world.collision_objects
    assert calls==[0.,.2]


def states(arm, broadcaster='active'):
    return SimpleNamespace(controller=[SimpleNamespace(name='joint_state_broadcaster',state=broadcaster),
        SimpleNamespace(name='elfin_arm_controller',state=arm)])


def test_sensor_early_controller_inactive_is_not_terminal_failure():
    samples=iter([states('unconfigured'),states('inactive'),states('active')]);now=[0.]
    result=wait_active_controllers(lambda:next(samples),deadline=1.,clock=lambda:now[0],
        pause=lambda seconds:now.__setitem__(0,now[0]+seconds))
    assert result.controller[1].state=='active' and now[0]==.4


@pytest.mark.parametrize('sample',[states('inactive'),states('active','inactive'),SimpleNamespace(controller=[])])
def test_neither_half_ready_nor_missing_controllers_authorize_cycle(sample):
    now=[0.]
    with pytest.raises(TimeoutError):
        wait_active_controllers(lambda:sample,deadline=.5,clock=lambda:now[0],
            pause=lambda seconds:now.__setitem__(0,now[0]+seconds))
    assert now[0]==.5


def test_controller_read_timeout_can_recover_without_new_readiness_budget():
    now=[0.];calls=[]
    def read():
        calls.append(now[0])
        if len(calls)==1:
            raise TimeoutError('ready_controllers_TIMEOUT')
        return states('active')
    result=wait_active_controllers(read,deadline=1.,clock=lambda:now[0],
        pause=lambda dt:now.__setitem__(0,now[0]+dt))
    assert result.controller[1].state=='active' and calls==[0.,.2]


def test_slow_controller_read_after_deadline_cannot_authorize_motion():
    now=[0.]
    def read():
        now[0]=1.1
        return states('active')
    with pytest.raises(TimeoutError,match='CONTROLLERS_NOT_ACTIVE_BEFORE_READINESS_DEADLINE'):
        wait_active_controllers(read,deadline=1.,clock=lambda:now[0],pause=lambda dt:None)


def observation(stamp=1, valid=True, height=True, source=1):
    header=SimpleNamespace(stamp=stamp,frame_id='world')
    domain=SimpleNamespace(valid=valid,box_id='measured',header=header)
    detection=SimpleNamespace(id='measured',header=header,height_valid=height,
        top_surface_valid=True,height_source=source,HEIGHT_SOURCE_MEASURED_SUPPORT=1)
    return SimpleNamespace(success=True,luggage=[detection]),domain


def test_incomplete_height_does_not_borrow_later_valid_domain():
    from luggage_sim_runtime.operation_readiness import wait_observed_detection
    early,domain=observation(height=False);complete,_=observation()
    responses=iter([early,complete]);now=[0.]
    detection,returned=wait_observed_detection(lambda _:next(responses),lambda:domain,
        deadline=1.,clock=lambda:now[0],pause=lambda dt:now.__setitem__(0,now[0]+dt))
    assert detection.height_valid and returned is domain and now[0]==.1


@pytest.mark.parametrize('kind',['stamp','frame','height','source','invalid','missing'])
def test_observation_join_refuses_incomplete_or_different_acquisition(kind):
    from luggage_sim_runtime.operation_readiness import wait_observed_detection
    response,domain=observation();now=[0.]
    response.luggage[0].header=SimpleNamespace(stamp=1,frame_id='world')
    if kind=='stamp':domain.header.stamp=2
    if kind=='frame':domain.header.frame_id='camera'
    if kind=='height':response.luggage[0].height_valid=False
    if kind=='source':response.luggage[0].height_source=0
    if kind=='invalid':domain.valid=False
    if kind=='missing':domain=None
    with pytest.raises(TimeoutError,match='COMPLETE_MATCHING_OBSERVATION_UNAVAILABLE'):
        wait_observed_detection(lambda _:response,lambda:domain,deadline=.5,
            clock=lambda:now[0],pause=lambda dt:now.__setitem__(0,now[0]+dt))
    assert now[0]==.5


def test_readiness_waits_for_declared_acm_without_ignoring_geometry():
    from moveit_msgs.msg import PlanningScene
    from moveit_msgs.srv import GetPlanningScene
    from luggage_planning.motion.planning_scene_client import set_acm_pair
    from luggage_sim_runtime.operation_readiness import wait_static_scene
    now=[0.];calls=[]
    response=scene([('uld',True)])
    response.scene.allowed_collision_matrix=PlanningScene().allowed_collision_matrix
    def read():
        calls.append(now[0])
        if len(calls)==2:
            set_acm_pair(response.scene.allowed_collision_matrix,'link','pedestal',True)
        return response
    assert wait_static_scene(read,{'uld'},deadline=1.,clock=lambda:now[0],
        pause=lambda dt:now.__setitem__(0,now[0]+dt),required_acm_pairs=[('link','pedestal')]) is response
    assert calls==[0.,.2]


def test_idle_pickup_requests_first_observation_and_joins_late_domain():
    from luggage_sim_runtime.operation_readiness import wait_observed_detection
    response, domain = observation()
    now, calls = [0.], []

    def request(budget):
        calls.append(budget)
        return response

    def read():
        return domain if calls and now[0] >= .02 else None

    box, joined = wait_observed_detection(
        request, read, deadline=.5, clock=lambda: now[0],
        pause=lambda elapsed: now.__setitem__(0, now[0]+elapsed))
    assert calls == [.5]
    assert joined is domain and box is response.luggage[0]
