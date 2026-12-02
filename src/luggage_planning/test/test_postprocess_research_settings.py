"""Behavioral controls for optional basis and swept-contact experiments."""
import time
import xml.etree.ElementTree as ET
import numpy as np
import pytest
from moveit_msgs.msg import PlanningScene, Constraints, CollisionObject
from geometry_msgs.msg import Pose
from shape_msgs.msg import SolidPrimitive
from test_postprocess_optimizer_adapters import simple_model
from luggage_planning.trajectory_postprocess.optimizer_settings import OptimizerSettings
from luggage_planning.trajectory_postprocess.scene_bridge import tesseract_scene


def test_more_spline_controls_remove_velocity_basis_infeasibility(tmp_path):
    from luggage_planning.trajectory_postprocess.drake_backend import optimize_spline
    retained=tesseract_scene(*simple_model(),PlanningScene(),tmp_path)
    names=[f'elfin_joint{i}' for i in range(1,7)]
    rows=np.zeros((2,6));rows[:,0]=[-.5,.5]
    kwargs=dict(duration_s=7.5,velocity_limit=.2,acceleration_limit=.2,
                deadline=time.monotonic()+15.)
    with pytest.raises(ValueError,match='NO_VALID_SOLUTION'):
        optimize_spline(retained[0],names,rows,(),[Constraints()],**kwargs)
    stamps,positions,velocities,accelerations,anchors=optimize_spline(
        retained[0],names,rows,(),[Constraints()],**kwargs,
        settings=OptimizerSettings(drake_minimum_samples=9))
    assert stamps[-1]<=7.5e9 and np.array_equal(positions[[0,-1]],rows)
    assert np.max(np.abs(velocities))<=.2+1e-6
    assert np.max(np.abs(accelerations))<=.2+1e-6


def test_continuous_manager_catches_collision_between_free_endpoints(tmp_path):
    from tesseract_robotics.tesseract_collision import ContactResultMap,ContactResultVector,ContactRequest,ContactTestType_ALL
    from luggage_planning.trajectory_postprocess.tesseract_oracle import StateOracle
    robot,semantic=simple_model();xml=ET.fromstring(robot)
    joint=xml.find("joint[@name='elfin_joint1']");joint.set('type','prismatic')
    joint.find('axis').set('xyz','1 0 0')
    tool=xml.find("link[@name='suction_contact_frame']")
    ET.SubElement(ET.SubElement(ET.SubElement(tool,'collision'),'geometry'),'sphere',radius='.02')
    obstacle=CollisionObject(id='middle');obstacle.header.frame_id='world'
    obstacle.primitives=[SolidPrimitive(type=SolidPrimitive.SPHERE,dimensions=[.03])]
    pose=Pose();pose.orientation.w=1.;pose.position.z=.6;obstacle.primitive_poses=[pose]
    scene=PlanningScene();scene.world.collision_objects=[obstacle]
    retained=tesseract_scene(ET.tostring(xml,encoding='unicode'),semantic,scene,tmp_path,continuous=True)
    names=[f'elfin_joint{i}' for i in range(1,7)]
    q0=np.zeros(6);q1=np.zeros(6);q0[0]=-.2;q1[0]=.2
    oracle=StateOracle(retained[0],names,deadline=time.monotonic()+5.)
    assert oracle.margins(q0,Constraints())[0]>0 and oracle.margins(q1,Constraints())[0]>0
    first=retained[0].getState(names,q0);last=retained[0].getState(names,q1)
    manager=retained[0].getContinuousContactManager()
    manager.setActiveCollisionObjects(retained[0].getJointGroup('elfin_arm').getActiveLinkNames())
    active=set(retained[0].getJointGroup("elfin_arm").getActiveLinkNames())
    for name in manager.getCollisionObjects():
        if name in active:
            manager.setCollisionObjectsTransform(name,first.link_transforms[name],last.link_transforms[name])
        else:
            manager.setCollisionObjectsTransform(name,first.link_transforms[name])
    contacts=ContactResultMap();manager.contactTest(contacts,ContactRequest(ContactTestType_ALL))
    vector=ContactResultVector();contacts.flattenCopyResults(vector)
    assert len(vector)>0 and min(contact.distance for contact in vector)<0


def test_settings_roundtrip_and_invalid_values():
    settings=OptimizerSettings(9,500,'cast_continuous',True)
    assert OptimizerSettings.deserialize(settings.serialize())==settings
    with pytest.raises(ValueError):OptimizerSettings(drake_minimum_samples=2)
    with pytest.raises(ValueError):OptimizerSettings(drake_major_iterations=0)


def test_trajopt_continuous_profile_preserves_exact_anchor_coordinates(tmp_path):
    from luggage_planning.trajectory_postprocess.trajopt_backend import optimize_rows
    retained=tesseract_scene(*simple_model(),PlanningScene(),tmp_path,continuous=True)
    rows=np.zeros((5,6));rows[1]=.6;rows[2]=-.4;rows[3]=.1;rows[-1]=.2
    records=[]
    result=optimize_rows(retained[0],[f'elfin_joint{i}' for i in range(1,7)],rows,(3,),
        remaining_s=5.,settings=OptimizerSettings(trajopt_collision_mode='cast_continuous',project_exact_anchors=True),
        diagnostics=lambda stage,**details:records.append((stage,details)))
    assert np.array_equal(result[[0,3,4]],rows[[0,3,4]])
    assert np.linalg.norm(np.diff(result,axis=0))<np.linalg.norm(np.diff(rows,axis=0))
    assert records[0][0]=='trajopt_anchor_residual' and records[0][1]['projected']


def test_refinement_checks_candidate_without_resetting_deadline(tmp_path):
    from luggage_planning.trajectory_postprocess.drake_backend import optimize_spline
    retained=tesseract_scene(*simple_model(),PlanningScene(),tmp_path)
    rows=np.zeros((2,6));rows[-1]=.2;records=[]
    result=optimize_spline(retained[0],[f'elfin_joint{i}' for i in range(1,7)],rows,(),[Constraints()],
        duration_s=10.,velocity_limit=.2,acceleration_limit=.2,deadline=time.monotonic()+5.,
        settings=OptimizerSettings(drake_minimum_samples=9,drake_refinement_rounds=2,drake_collision_clearance=.002),
        diagnostics=lambda stage,**details:records.append((stage,details)))
    assert np.array_equal(result[1][[0,-1]],rows)
    assert [details for stage,details in records if stage=='drake_refinement_check']==[dict(refinement=0,violations=[])]


def test_exact_robot_link_exception_keeps_mesh_and_rejects_unknown(tmp_path):
    from luggage_planning.trajectory_postprocess.scene_bridge import export_scene
    mesh=tmp_path/'triangle.ply';mesh.write_text('ply\nformat ascii 1.0\nelement vertex 3\nproperty float x\nproperty float y\nproperty float z\nelement face 1\nproperty list uchar int vertex_indices\nend_header\n0 0 0\n0.1 0 0\n0 0.1 0\n3 0 1 2\n')
    robot,semantic=simple_model();xml=ET.fromstring(robot)
    for name in ['link1','link2']:
        link=xml.find(f"link[@name='{name}']")
        ET.SubElement(ET.SubElement(ET.SubElement(link,'collision'),'geometry'),'mesh',filename=str(mesh))
    robot=ET.tostring(xml,encoding='unicode')
    converted,_,_=export_scene(robot,semantic,PlanningScene(),tmp_path,robot_mesh_policy='convex',exact_robot_links=('link2',))
    tree=ET.fromstring(converted)
    assert tree.find("link[@name='link1']/collision/geometry/convex_mesh") is not None
    assert tree.find("link[@name='link2']/collision/geometry/mesh") is not None
    with pytest.raises(ValueError,match='EXACT_ROBOT_LINK_UNKNOWN'):
        export_scene(robot,semantic,PlanningScene(),tmp_path,robot_mesh_policy='convex',exact_robot_links=('unknown',))


def test_joint_interpolation_trajopt_avoids_mid_edge_obstacle(tmp_path):
    from luggage_planning.trajectory_postprocess.trajopt_backend import optimize_rows
    from luggage_planning.trajectory_postprocess.tesseract_oracle import StateOracle
    robot,semantic=simple_model();xml=ET.fromstring(robot)
    for index,axis in [(1,'1 0 0'),(2,'0 1 0')]:
        joint=xml.find(f"joint[@name='elfin_joint{index}']");joint.set('type','prismatic');joint.find('axis').set('xyz',axis)
    tool=xml.find("link[@name='suction_contact_frame']")
    ET.SubElement(ET.SubElement(ET.SubElement(tool,'collision'),'geometry'),'sphere',radius='.02')
    obj=CollisionObject(id='middle');obj.header.frame_id='world'
    obj.primitives=[SolidPrimitive(type=SolidPrimitive.SPHERE,dimensions=[.03])]
    pose=Pose();pose.orientation.w=1.;pose.position.z=.6;obj.primitive_poses=[pose]
    scene=PlanningScene();scene.world.collision_objects=[obj]
    retained=tesseract_scene(ET.tostring(xml,encoding='unicode'),semantic,scene,tmp_path)
    rows=np.zeros((3,6));rows[0,0]=-.2;rows[1,1]=.12;rows[-1,0]=.2
    names=[f'elfin_joint{i}' for i in range(1,7)]
    result=optimize_rows(retained[0],names,rows,(),remaining_s=5.,
        settings=OptimizerSettings(trajopt_collision_mode='discrete_continuous',trajopt_segment_length=.01,project_exact_anchors=True))
    oracle=StateOracle(retained[0],names,deadline=time.monotonic()+5.)
    assert np.array_equal(result[[0,-1]],rows[[0,-1]])
    margins=[oracle.margins(a*(1-u)+b*u,Constraints())[0] for a,b in zip(result,result[1:]) for u in np.linspace(0,1,81)]
    assert min(margins)>=-1e-5


@pytest.mark.parametrize('solver',['snopt','ipopt'])
def test_solver_choices_preserve_same_bounded_trajectory_contract(tmp_path,solver):
    from luggage_planning.trajectory_postprocess.drake_backend import optimize_spline
    retained=tesseract_scene(*simple_model(),PlanningScene(),tmp_path)
    rows=np.zeros((2,6));rows[-1]=.2
    stamps,positions,velocity,acceleration,_=optimize_spline(retained[0],
        [f'elfin_joint{i}' for i in range(1,7)],rows,(),[Constraints()],
        duration_s=10.,velocity_limit=.2,acceleration_limit=.2,deadline=time.monotonic()+10.,
        settings=OptimizerSettings(drake_minimum_samples=9,drake_solver=solver))
    assert np.array_equal(positions[[0,-1]],rows) and stamps[-1]<10e9
    assert np.max(np.abs(velocity))<=.2+1e-6 and np.max(np.abs(acceleration))<=.2+1e-6


def test_total_iteration_budget_changes_solver_stop_not_wall_deadline(tmp_path):
    from luggage_planning.trajectory_postprocess.drake_backend import optimize_spline
    retained=tesseract_scene(*simple_model(),PlanningScene(),tmp_path)
    rows=np.zeros((2,6));rows[-1]=.2;events=[]
    kwargs=dict(duration_s=10.,velocity_limit=.2,acceleration_limit=.2,deadline=time.monotonic()+10.)
    names=[f'elfin_joint{i}' for i in range(1,7)]
    with pytest.raises(ValueError,match='kIterationLimit'):
        optimize_spline(retained[0],names,rows,(),[Constraints()],**kwargs,
            settings=OptimizerSettings(drake_minimum_samples=9,drake_total_iterations=1),
            diagnostics=lambda stage,**details:events.append((stage,details)))
    assert next(details['info'] for stage,details in events if stage=='drake_solver_return')==31
    settings=OptimizerSettings(drake_minimum_samples=9,drake_total_iterations=50000)
    assert OptimizerSettings.deserialize(settings.serialize())==settings
    result=optimize_spline(retained[0],names,rows,(),[Constraints()],**kwargs,settings=settings)
    assert np.array_equal(result[1][[0,-1]],rows) and result[0][-1]<10e9
    with pytest.raises(ValueError):OptimizerSettings(drake_total_iterations=-1)
