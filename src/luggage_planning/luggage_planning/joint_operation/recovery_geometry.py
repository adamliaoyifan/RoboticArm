"""Current-scene pickup return targets, using measured attached box geometry.

All poses/coordinates here are world or explicitly support-local. Dimensions
are sizes. The configured platform is a known static support, not a source of
cargo dimensions. Existing safety envelope and release gap remain unchanged.
"""
from dataclasses import dataclass,replace
import hashlib
import numpy as np
from scipy.spatial.transform import Rotation

from luggage_planning.joint_operation.aperture_geometry import box_vertices,transform_vertices
from luggage_planning.joint_operation.scene_admission import _pose
from luggage_planning.joint_operation.scenes import build_operation_scenes,same_payload_object
from luggage_planning.joint_operation.planner import OperationCandidate
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.place.waypoint_generator import (
    PLACE_RELEASE_GAP_M,DEFAULT_PLACE_CLEARANCE_Z,EXIT_EXTRA_LIFT_M,
)


@dataclass(frozen=True)
class RecoveryTarget:
    support_id: str
    world_from_settled_box: Transform
    world_from_release_box: Transform
    world_from_release_tool: Transform
    world_from_entry_tool: Transform
    world_from_retreat_tool: Transform
    support_identity: str


def pickup_return_target(scene,geometry,original_box,*,vertical=None):
    from luggage_planning.joint_operation.search_keys import input_key
    supports=[obj for obj in scene.world.collision_objects if obj.id=='pickup_platform']
    if len(supports)!=1:raise ValueError('RECOVERY_CURRENT_PICKUP_SUPPORT_REQUIRED')
    support=supports[0]
    if (support.header.frame_id!='world' or support.operation!=support.ADD or len(support.primitives)!=1
            or len(support.primitive_poses)!=1 or support.meshes or support.planes
            or support.primitives[0].type!=support.primitives[0].BOX):
        raise ValueError('RECOVERY_SUPPORT_WORLD_BOX_REQUIRED')
    size=tuple(support.primitives[0].dimensions)
    if len(size)!=3 or not all(np.isfinite(value) and value>0 for value in size):
        raise ValueError('RECOVERY_SUPPORT_DIMENSIONS_INVALID')
    world_from_support=_pose(support.pose).compose(_pose(support.primitive_poses[0]))
    support_from_world=world_from_support.inverse()
    for pose in (world_from_support,original_box):
        if not np.allclose(Rotation.from_quat(pose.quaternion_xyzw).apply((0.,0.,1.)),(0.,0.,1.),
                           atol=1e-7,rtol=0):
            raise ValueError('RECOVERY_REQUIRES_UPRIGHT_BOX_AND_HORIZONTAL_SUPPORT')
    local=support_from_world.compose(original_box)
    settled_local=Transform((local.translation[0],local.translation[1],size[2]/2+geometry.measured_dimensions_wdh[2]/2),
                           local.quaternion_xyzw)
    settled=world_from_support.compose(settled_local)
    # The complete conservative footprint must fit on known support; no
    # permissive envelope shrinking or nominal-only footprint shortcut.
    centre,quat=geometry.conservative_pose_at_box(settled.translation,settled.quaternion_xyzw)
    envelope_pose=support_from_world.compose(Transform(centre,quat))
    points=transform_vertices(envelope_pose,box_vertices(geometry.conservative.dimensions_wdh))
    if any(np.max(np.abs(points[:,axis]))>size[axis]/2+1e-7 for axis in (0,1)):
        raise ValueError('RECOVERY_FOOTPRINT_OUTSIDE_SUPPORT')
    gap = PLACE_RELEASE_GAP_M if vertical is None else vertical.release_gap_m
    released=Transform((settled.translation[0],settled.translation[1],settled.translation[2]+gap),
                       settled.quaternion_xyzw)
    if np.min(points[:,2])+gap<=size[2]/2+1e-7:
        raise ValueError('RECOVERY_RELEASE_ENVELOPE_NOT_CLEAR')
    tool_from_box=Transform(geometry.t_tool_box_translation,geometry.t_tool_box_quaternion_xyzw)
    release_tool=released.compose(tool_from_box.inverse())
    def raised(amount):
        return Transform((release_tool.translation[0],release_tool.translation[1],release_tool.translation[2]+amount),
                         release_tool.quaternion_xyzw)
    return RecoveryTarget(support.id,settled,released,release_tool,raised(DEFAULT_PLACE_CLEARANCE_Z),
        raised(DEFAULT_PLACE_CLEARANCE_Z+EXIT_EXTRA_LIFT_M),input_key('recovery-support',support))


def recovery_candidate(snapshot,geometry,current_tool,original_box,*,pickup_object_id,request_id,vertical=None):
    """Verify and replace only our measured attachment in a private snapshot."""
    from moveit_msgs.msg import PlanningScene
    from rclpy.serialization import deserialize_message,serialize_message
    scene=deserialize_message(snapshot.scene_cdr,PlanningScene)
    if scene.is_diff or scene.robot_state.is_diff:raise ValueError('RECOVERY_FULL_SCENE_REQUIRED')
    attached=tuple(scene.robot_state.attached_collision_objects)
    if len(attached)!=1 or attached[0].object.id!=pickup_object_id:
        raise ValueError('RECOVERY_EXACT_OWNED_ATTACHMENT_REQUIRED')
    target=pickup_return_target(scene,geometry,original_box,vertical=vertical)
    scene.robot_state.attached_collision_objects=[]
    raw=serialize_message(scene)
    baseline=replace(snapshot,scene_cdr=raw,scene_content_hash=hashlib.sha256(raw).hexdigest(),proposal_scene_hash='')
    tool_from_box=Transform(geometry.t_tool_box_translation,geometry.t_tool_box_quaternion_xyzw)
    current_box=current_tool.compose(tool_from_box)
    scenes=build_operation_scenes(baseline,pickup_object_id=pickup_object_id,geometry=geometry,
        world_from_pick_box=current_box,world_from_settled_box=target.world_from_settled_box)
    expected=deserialize_message(scenes.carry.scene_cdr,PlanningScene).robot_state.attached_collision_objects[0]
    if (attached[0].link_name!=expected.link_name or sorted(attached[0].touch_links)!=sorted(expected.touch_links)
            or not same_payload_object(attached[0].object,expected.object)):
        raise ValueError('RECOVERY_LIVE_ATTACHMENT_GEOMETRY_MISMATCH')
    return OperationCandidate(request_id,current_box,current_tool,target.world_from_release_box,
        target.world_from_release_tool,target.world_from_settled_box,geometry,scenes,current_tool,current_tool,
        target.world_from_entry_tool,target.world_from_retreat_tool),target
