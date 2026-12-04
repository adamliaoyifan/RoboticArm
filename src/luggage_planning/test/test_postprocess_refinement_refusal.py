import time
import xml.etree.ElementTree as ET
import numpy as np
import pytest
from moveit_msgs.msg import PlanningScene,Constraints,CollisionObject
from geometry_msgs.msg import Pose
from shape_msgs.msg import SolidPrimitive
from test_postprocess_optimizer_adapters import simple_model
from luggage_planning.trajectory_postprocess.scene_bridge import tesseract_scene
from luggage_planning.trajectory_postprocess.drake_backend import optimize_spline
from luggage_planning.trajectory_postprocess.optimizer_settings import OptimizerSettings


def test_native_checker_rejects_collision_missed_by_spline_refinement(tmp_path):
    robot,semantic=simple_model();xml=ET.fromstring(robot)
    joint=xml.find("joint[@name='elfin_joint1']");joint.set('type','prismatic');joint.find('axis').set('xyz','1 0 0')
    tool=xml.find("link[@name='suction_contact_frame']")
    ET.SubElement(ET.SubElement(ET.SubElement(tool,'collision'),'geometry'),'sphere',radius='.005')
    obj=CollisionObject(id='between_samples');obj.header.frame_id='world'
    obj.primitives=[SolidPrimitive(type=SolidPrimitive.SPHERE,dimensions=[.012])]
    pose=Pose();pose.orientation.w=1.;pose.position.x=.05;pose.position.z=.6;obj.primitive_poses=[pose]
    scene=PlanningScene();scene.world.collision_objects=[obj]
    retained=tesseract_scene(ET.tostring(xml,encoding='unicode'),semantic,scene,tmp_path)
    rows=np.zeros((2,6));rows[-1,0]=.2;records=[]
    # Finite proposal samples can still miss a collision after refinement.
    # The execution boundary must reject that complete timed proposal.
    import os
    from rclpy.serialization import serialize_message
    from trajectory_msgs.msg import JointTrajectory,JointTrajectoryPoint
    from luggage_planning.trajectory_postprocess.native_worker import FrozenPostprocessInput,NativePostprocessWorker
    binary=os.environ.get('POSTPROCESS_TEST_WORKER')
    if not binary:pytest.skip('explicit native checker required')
    seed=JointTrajectory(joint_names=[f'elfin_joint{i}' for i in range(1,7)])
    for index,row in enumerate(rows):
        point=JointTrajectoryPoint(positions=row.tolist(),velocities=[0.]*6,accelerations=[0.]*6)
        point.time_from_start.sec=index*10;seed.points.append(point)
    frozen=FrozenPostprocessInput(ET.tostring(xml,encoding='unicode'),semantic,serialize_message(scene),
        (serialize_message(Constraints()),),serialize_message(seed),(),.2,.2)
    worker=NativePostprocessWorker(binary,scratch_directory=tmp_path,recorder=lambda name,data:None,
        backend='drake',optimizer_settings=OptimizerSettings(drake_minimum_samples=9,drake_refinement_rounds=2))
    with pytest.raises(RuntimeError,match='TIMED_STATE_INVALID.*COLLISION'):
        worker.generate(frozen,deadline=time.monotonic()+10.,cancelled=lambda:False)
