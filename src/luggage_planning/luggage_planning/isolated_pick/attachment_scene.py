"""Install the confirmed conservative body using the shared owned-body diff."""
from copy import deepcopy

from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.joint_operation.scenes import (
    _box, _reset_payload_contacts, owned_payload_diff, same_payload_object, SUCTION_TOUCH_LINKS,
)
from luggage_planning.motion.planning_scene_client import BOX_OBJECT_ID


def apply_confirmed_attachment(scene_client, geometry):
    from moveit_msgs.msg import AttachedCollisionObject, PlanningSceneComponents
    components = (PlanningSceneComponents.WORLD_OBJECT_GEOMETRY|
        PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS|PlanningSceneComponents.ALLOWED_COLLISION_MATRIX)
    live = scene_client.get_scene(components)
    if live is None:return False,'ACTUAL_ATTACHMENT_SCENE_UNAVAILABLE'
    if any(obj.object.id!=BOX_OBJECT_ID for obj in live.robot_state.attached_collision_objects):
        return False,'UNRELATED_ATTACHMENT_PRESENT'
    desired = deepcopy(live)
    desired.world.collision_objects = [obj for obj in desired.world.collision_objects if obj.id!=BOX_OBJECT_ID]
    envelope = geometry.conservative
    body = _box(BOX_OBJECT_ID,envelope.dimensions_wdh,
        Transform(envelope.t_tcp_box_translation,envelope.t_tcp_box_quaternion_xyzw),'suction_contact_frame')
    desired.robot_state.attached_collision_objects = [AttachedCollisionObject(
        link_name='suction_contact_frame',touch_links=list(SUCTION_TOUCH_LINKS),object=body)]
    _reset_payload_contacts(desired,BOX_OBJECT_ID)
    ok,message = scene_client.apply_diff(owned_payload_diff(live,desired,BOX_OBJECT_ID))
    if not ok:return False,message
    fresh = scene_client.get_scene(components)
    attached = fresh.robot_state.attached_collision_objects if fresh else []
    if (len(attached)!=1 or attached[0].link_name!='suction_contact_frame'
            or not same_payload_object(attached[0].object,body)):
        return False,'ACTUAL_ATTACHMENT_SCENE_CONFIRMATION_FAILED'
    return True,'CONFIRMED_CONSERVATIVE_ATTACHMENT_INSTALLED'
