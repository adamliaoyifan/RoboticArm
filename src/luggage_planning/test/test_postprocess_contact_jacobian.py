"""Contact Jacobian controls on smooth near-contact and penetration states."""
import time
import xml.etree.ElementTree as ET
import numpy as np
import pytest
from geometry_msgs.msg import Pose
from moveit_msgs.msg import PlanningScene, CollisionObject, Constraints, JointConstraint
from shape_msgs.msg import SolidPrimitive
from pydrake.autodiffutils import InitializeAutoDiff, ExtractGradient, ExtractValue
from luggage_planning.trajectory_postprocess.scene_bridge import tesseract_scene
from luggage_planning.trajectory_postprocess.tesseract_oracle import StateOracle
from test_postprocess_optimizer_adapters import simple_model


@pytest.mark.parametrize('angle',[.13,.25,.6])
@pytest.mark.parametrize('manager',['bullet','fcl'])
def test_contact_jacobian_matches_smooth_distance_and_joint_constraint_differences(tmp_path,angle,manager):
    robot,srdf=simple_model();tree=ET.fromstring(robot)
    tool=next(link for link in tree.findall('link') if link.attrib['name']=='suction_contact_frame')
    collision=ET.SubElement(tool,'collision');ET.SubElement(collision,'origin',xyz='.2 0 0')
    ET.SubElement(ET.SubElement(collision,'geometry'),'sphere',radius='.03')
    scene=PlanningScene();obj=CollisionObject(id='obstacle');obj.header.frame_id='world'
    pose=Pose();pose.orientation.w=1.;pose.position.x=.16;pose.position.y=.1;pose.position.z=.6
    obj.primitives=[SolidPrimitive(type=SolidPrimitive.SPHERE,dimensions=[.04])];obj.primitive_poses=[pose]
    scene.world.collision_objects=[obj]
    retained=tesseract_scene(ET.tostring(tree,encoding='unicode'),srdf,scene,tmp_path,contact_manager=manager)
    if manager == 'fcl':
        with pytest.raises(ValueError,match='CONTACT_JACOBIAN_BACKEND_UNQUALIFIED'):
            StateOracle(retained[0],[f'elfin_joint{i}' for i in range(1,7)],deadline=time.monotonic()+5.,derivative_mode='contact_jacobian')
        return
    oracle=StateOracle(retained[0],[f'elfin_joint{i}' for i in range(1,7)],deadline=time.monotonic()+5.,derivative_mode='contact_jacobian')
    constraints=Constraints(joint_constraints=[JointConstraint(joint_name='elfin_joint1',position=.2,tolerance_above=1.,tolerance_below=1.)])
    q=np.zeros(6);q[0]=angle
    before=oracle.calls;result=oracle.differentiable(constraints)(InitializeAutoDiff(q))
    assert oracle.calls-before==1  # One collision query, not13.
    assert np.allclose(ExtractValue(result).reshape(-1),oracle.margins(q,constraints),atol=1e-9)
    numeric=np.zeros((3,6))
    for index in range(6):
        delta=np.zeros(6);delta[index]=1e-6
        numeric[:,index]=(oracle.margins(q+delta,constraints)-oracle.margins(q-delta,constraints))/(2e-6)
    assert np.allclose(ExtractGradient(result),numeric,atol=1e-5,rtol=1e-5)


def test_unknown_derivative_mode_refused():
    with pytest.raises(ValueError,match='UNKNOWN_DERIVATIVE_MODE'):
        StateOracle(None,[],deadline=1.,derivative_mode='unknown')
