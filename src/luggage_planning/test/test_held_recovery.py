"""Current-scene return geometry and independent three-leg plan controls."""
from dataclasses import replace
import hashlib
from types import SimpleNamespace
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from moveit_msgs.msg import PlanningScene
from rclpy.serialization import serialize_message,deserialize_message

from luggage_planning.joint_operation.recovery_geometry import recovery_candidate,pickup_return_target
from luggage_planning.joint_operation.recovery_planner import HeldReturnPlanner,admit_return_plan
from luggage_planning.joint_operation.single_path_certification import ViewMotionCertificate
from luggage_planning.joint_operation.scenes import _box
from luggage_planning.placement_prior.contracts import Transform
from test_joint_search import bundle
from test_joint_operation_contracts import example_plan


def held_fixture():
    values=bundle();candidate=values[1]
    source=candidate.scenes.carry
    scene=deserialize_message(source.scene_cdr,PlanningScene)
    xyz=candidate.world_from_pick_box.translation
    height=candidate.predicted_attachment.measured_dimensions_wdh[2]
    support=_box('pickup_platform',(2.,2.,.1),Transform((xyz[0],xyz[1],xyz[2]-height/2-.05),(0.,0.,0.,1.)),'world')
    scene.world.collision_objects.append(support)
    raw=serialize_message(scene)
    snapshot=replace(source,scene_cdr=raw,scene_content_hash=hashlib.sha256(raw).hexdigest())
    return values,snapshot,scene


def test_return_target_uses_current_support_measured_dimensions_and_unchanged_envelope():
    values,snapshot,scene=held_fixture();candidate=values[1]
    geometry=candidate.predicted_attachment
    result,target=recovery_candidate(snapshot,geometry,candidate.world_from_pick_tool,candidate.world_from_pick_box,
        pickup_object_id=candidate.scenes.pickup_object_id,request_id='return')
    assert result.predicted_attachment is geometry
    assert target.world_from_settled_box.translation==pytest.approx(candidate.world_from_pick_box.translation)
    assert target.world_from_release_box.translation[2]-target.world_from_settled_box.translation[2]==pytest.approx(.05)
    assert len(deserialize_message(result.scenes.carry.scene_cdr,PlanningScene).robot_state.attached_collision_objects)==1
    assert not deserialize_message(result.scenes.retreat.scene_cdr,PlanningScene).robot_state.attached_collision_objects


@pytest.mark.parametrize('damage',['attachment','support','footprint','tilt'])
def test_changed_attachment_or_unqualified_support_refuses_return(damage):
    values,snapshot,scene=held_fixture();candidate=values[1]
    if damage=='attachment':scene.robot_state.attached_collision_objects[0].object.primitives[0].dimensions[0]+=.01
    if damage=='support':scene.world.collision_objects=[obj for obj in scene.world.collision_objects if obj.id!='pickup_platform']
    if damage=='footprint':
        next(obj for obj in scene.world.collision_objects if obj.id=='pickup_platform').primitives[0].dimensions[0]=.1
    original=candidate.world_from_pick_box
    if damage=='tilt':original=Transform(original.translation,tuple(Rotation.from_euler('x',.1).as_quat()))
    raw=serialize_message(scene);snapshot=replace(snapshot,scene_cdr=raw,scene_content_hash=hashlib.sha256(raw).hexdigest())
    with pytest.raises(ValueError,match='RECOVERY_'):
        recovery_candidate(snapshot,candidate.predicted_attachment,candidate.world_from_pick_tool,original,
            pickup_object_id=candidate.scenes.pickup_object_id,request_id='return')


def test_return_plan_is_three_independently_certified_legs_with_original_deadline():
    values,snapshot,_=held_fixture();candidate=values[1]
    matrix=np.eye(4);matrix[:3,:3]=Rotation.from_quat(candidate.world_from_pick_tool.quaternion_xyzw).as_matrix()
    matrix[:3,3]=candidate.world_from_pick_tool.translation
    model=SimpleNamespace(urdf=SimpleNamespace(tcp=lambda q,path:matrix),path=(),matches=lambda q,pose:True)
    receipts=[]
    def certify(scene,leg,digest,**kwargs):
        receipts.append((scene,leg,kwargs))
        return ViewMotionCertificate(True,'fixture','certificate-'+leg.name)
    planner=HeldReturnPlanner(model,values[3],values[4],SimpleNamespace(certify=certify),
        velocity_scale=.2,acceleration_scale=.1,clock=lambda:1.)
    failed=replace(example_plan(),identity=values[0].identity)
    plan=planner.prepare(failed,snapshot,candidate.predicted_attachment,values[0].start_joints,
        request_id='return',robot_state_stamp_ns=1,pickup_object_id=candidate.scenes.pickup_object_id,
        deadline=100.,cancelled=lambda:False,source_current=lambda *args:True,record=lambda *args:None)
    assert admit_return_plan(plan) is plan
    assert [leg.name for _,leg,_ in receipts]==['return_carry','return_lower','return_retreat']
    assert all(kwargs['deadline']==100. for _,_,kwargs in receipts)
    assert plan.failed_plan_digest==failed.plan_digest
    with pytest.raises(ValueError,match='EXACT_CERTIFIED_HELD_RETURN'):
        admit_return_plan(replace(plan,deadline=101.))
