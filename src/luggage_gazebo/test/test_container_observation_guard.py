"""A pre-pick view must protect the observed pickup box outside the ULD guard."""
from copy import deepcopy
import pytest
from luggage_msgs.msg import DetectedLuggage
from luggage_sim_runtime.operation_container_observation import measured_pickup_guard
from test_observed_suction_domain import record
from luggage_perception.ros_suction_domain import domain_to_message


def inputs():
    domain=domain_to_message(record())
    detection=DetectedLuggage(id=domain.box_id,header=domain.header,pose=domain.box_pose_world,
        width=domain.box_wdh[0],depth=domain.box_wdh[1],height=domain.box_wdh[2],
        top_surface_valid=True,height_valid=True,height_source=DetectedLuggage.HEIGHT_SOURCE_MEASURED_SUPPORT)
    return detection,domain


def test_guard_uses_exact_measured_geometry():
    detection,domain=inputs()
    obstacle=measured_pickup_guard(detection,domain)
    assert obstacle.header.frame_id=='world'
    assert list(obstacle.primitives[0].dimensions)==list(domain.box_wdh)
    assert obstacle.primitive_poses[0]==domain.box_pose_world
    assert obstacle.pose.orientation.w==1.


def test_unmeasured_or_changed_geometry_cannot_protect_a_view_with_guessed_box():
    detection,domain=inputs();detection.height_valid=False
    with pytest.raises(ValueError,match='disagree'):measured_pickup_guard(detection,domain)
    detection,domain=inputs();detection.width+=.01
    with pytest.raises(ValueError,match='disagree'):measured_pickup_guard(detection,domain)


@pytest.mark.parametrize('aperture',[True,False])
def test_observation_and_return_goals_retain_measured_pickup_obstacle(tmp_path,monkeypatch,aperture):
    from types import SimpleNamespace as NS
    from moveit_msgs.msg import PlanningScene
    from test_operation_sim_driver import driver_module
    from test_startup_observation import setup_launch
    module=driver_module()
    monkeypatch.setattr(module.time,'sleep',lambda _:None)
    detection,domain=inputs()
    obstacle=measured_pickup_guard(detection,domain)
    scene=PlanningScene()
    predicted=[]
    def select(host,joints,**kwargs):
        predicted.extend(deepcopy(kwargs['scene'].world.collision_objects))
        return [0.]*len(joints)
    monkeypatch.setattr(module,'aperture_joint_values',select)
    goals=[]
    terminal=module.MoveGroup.Impl.GetResultService.Response(status=4)
    terminal.result.error_code.val=1
    host=NS(launch=setup_launch(tmp_path),extra_views={},images={},joint=None,move='move',
        read_scene=lambda *args,**kwargs:NS(scene=scene),record=lambda *args:None,
        action=lambda client,goal,*args,**kwargs:(goals.append(deepcopy(goal)) or terminal),
        map_session=NS(validity=lambda **kwargs:NS(last_integrated_stamp_ns=1)))
    name=module.APERTURE_VIEW if aperture else 'portal_observe_sim'
    module.OperationSimDriver.observe_pose(host,name,protect_unknown_interior=True,
        extra_collision_objects=(obstacle,))
    objects=goals[0].planning_options.planning_scene_diff.world.collision_objects
    assert len(goals)==1
    assert next(obj for obj in objects if obj.id==obstacle.id)==obstacle
    assert any(obj.id=='diagnostic-startup-unknown-interior' for obj in objects)
    if aperture:
        assert predicted==[obstacle]
