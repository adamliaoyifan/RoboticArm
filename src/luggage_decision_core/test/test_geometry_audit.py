"""Installed identity checks allow representational drift, reject changed cargo."""
import copy
import math
import pytest
from moveit_msgs.msg import CollisionObject
from geometry_msgs.msg import Pose
from shape_msgs.msg import SolidPrimitive
from luggage_decision_tools.geometry_audit import collision_object_equal


def object_fixture():
    obj=CollisionObject(id='previous_cargo')
    obj.header.frame_id='world';obj.pose.orientation.w=1.
    obj.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=[.2,.3,.4])]
    pose=Pose();pose.orientation.z=math.sin(.4);pose.orientation.w=math.cos(.4)
    obj.primitive_poses=[pose]
    return obj


def test_quaternion_sign_and_normalization_preserve_geometry():
    source=object_fixture();equivalent=copy.deepcopy(source)
    equivalent.primitive_poses[0].orientation.z*=-1.0000000000000002
    equivalent.primitive_poses[0].orientation.w*=-1.0000000000000002
    assert collision_object_equal(source,equivalent)


@pytest.mark.parametrize('mutation',['translation','rotation','local_translation','dimensions','id','frame','missing_shape'])
def test_world_mutation_is_not_normalization(mutation):
    source=object_fixture();changed=copy.deepcopy(source)
    if mutation=='translation':changed.pose.position.x+=1e-8
    if mutation=='rotation':changed.pose.orientation.x+=1e-8
    if mutation=='local_translation':changed.primitive_poses[0].position.z+=1e-8
    if mutation=='dimensions':changed.primitives[0].dimensions[0]+=1e-8
    if mutation=='id':changed.id='changed'
    if mutation=='frame':changed.header.frame_id='changed'
    if mutation=='missing_shape':changed.primitives=[]
    assert not collision_object_equal(source,changed)
