"""Exact owned-payload scenes for read-only independent planning."""
from dataclasses import replace
import hashlib
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.joint_operation.scenes import _box, _reset_payload_contacts, same_payload_object
from luggage_planning.motion.planning_scene_client import BOX_OBJECT_ID


def phase_scene(snapshot, *, geometry, world_box, loaded, object_id=BOX_OBJECT_ID):
    """Only replace the explicitly owned body; preserve all other obstacles."""
    from moveit_msgs.msg import AttachedCollisionObject, PlanningScene
    from rclpy.serialization import deserialize_message, serialize_message
    from luggage_planning.joint_operation.scenes import SUCTION_TOUCH_LINKS
    scene = deserialize_message(snapshot.scene_cdr,PlanningScene)
    attached = list(scene.robot_state.attached_collision_objects)
    envelope = geometry.conservative
    expected = _box(object_id,envelope.dimensions_wdh,
        Transform(envelope.t_tcp_box_translation,envelope.t_tcp_box_quaternion_xyzw),
        'suction_contact_frame')
    if loaded:
        if (len(attached)!=1 or attached[0].object.id!=object_id
                or attached[0].link_name!='suction_contact_frame'
                or not same_payload_object(attached[0].object,expected)):
            raise ValueError('ACTUAL_ATTACHMENT_SCENE_MISMATCH')
        attached[0].touch_links = list(SUCTION_TOUCH_LINKS)
    elif attached:
        raise ValueError('UNLOADED_PHASE_HAS_ATTACHMENT')
    scene.world.collision_objects = [obj for obj in scene.world.collision_objects if obj.id!=object_id]
    if not loaded:
        # The physical resting box, not its downward-grown transport enclosure.
        scene.world.collision_objects.append(_box(object_id,geometry.measured_dimensions_wdh,world_box,'world'))
    _reset_payload_contacts(scene,object_id)
    raw = serialize_message(scene)
    return replace(snapshot,scene_cdr=raw,scene_content_hash=hashlib.sha256(raw).hexdigest(),proposal_scene_hash='')
