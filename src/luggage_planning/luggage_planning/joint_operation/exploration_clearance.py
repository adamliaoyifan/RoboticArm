"""Private ULD envelope for unloaded view proposals only."""
from dataclasses import replace
import hashlib

import numpy as np
from scipy.spatial.transform import Rotation

from luggage_description.collision_policy import PENETRATION_TOLERANCE_M
from .scene_admission import _mesh_vertices, _pose
from .tool_arm_acm_policy import validate_tool_arm_acm

CLEARANCE_M = .002


class ClearanceRefused(ValueError):
    """Positive evidence of a geometric refusal before submission."""

    def __init__(self, minimum_m):
        super().__init__('EXPLORATION_CLEARANCE_REFUSED')
        self.minimum_m = minimum_m


def _cover(triangles):
    """Enclose every triangle plus the clearance ball in a solid box.

    Prefer a tight box in container axes or along the sloping wall.
    Group similar bounds to limit shape count. Quantization only chooses
    groups, never rounds the actual enclosing faces inwards.
    """
    rotations = Rotation.from_euler('x', [0., 45., -45.], degrees=True)
    points = triangles @ rotations.as_matrix()[:, None]
    low, high = points.min(axis=2), points.max(axis=2)
    padding = CLEARANCE_M + PENETRATION_TOLERANCE_M
    choice = np.prod(high-low+2*padding, axis=2).argmin(axis=0)
    for i, rotation in enumerate(rotations):
        bounds = np.hstack((low[i, choice == i], high[i, choice == i]))
        if not len(bounds):
            continue
        _, index = np.unique(np.round(bounds/.1), axis=0, return_inverse=True)
        lower = np.full((index.max()+1, 3), np.inf)
        upper = -lower
        np.minimum.at(lower, index, bounds[:, :3])
        np.maximum.at(upper, index, bounds[:, 3:])
        centres = rotation.apply((upper+lower)/2)
        for centre, size in zip(centres, upper-lower+2*padding):
            yield centre, size, rotation.as_quat()


def proposal_snapshot(snapshot, container_id):
    from geometry_msgs.msg import Pose
    from moveit_msgs.msg import PlanningScene
    from rclpy.serialization import deserialize_message, serialize_message
    from shape_msgs.msg import SolidPrimitive

    scene = deserialize_message(snapshot.scene_cdr, PlanningScene)
    if scene.is_diff or scene.robot_state.is_diff or scene.robot_state.attached_collision_objects:
        raise ValueError('FULL_UNLOADED_EXPLORATION_SCENE_REQUIRED')
    validate_tool_arm_acm(scene.allowed_collision_matrix)
    objects = [obj for obj in scene.world.collision_objects if obj.id == container_id]
    if len(objects) != 1:
        raise ValueError('EXPLORATION_ULD_REQUIRED')
    obj = objects[0]
    vertices, faces = _mesh_vertices(obj)
    # Work in object coordinates so every primitive inherits the same pose,
    # object ID and ACM as the original mesh. Keep the mesh itself intact.
    pose = _pose(obj.pose)
    local = Rotation.from_quat(pose.quaternion_xyzw).inv().apply(vertices-pose.translation)
    for centre, size, quat in _cover(local[faces]):
        primitive = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=size.tolist())
        box = Pose()
        box.position.x, box.position.y, box.position.z = centre.tolist()
        box.orientation.x, box.orientation.y, box.orientation.z, box.orientation.w = quat.tolist()
        obj.primitives.append(primitive)
        obj.primitive_poses.append(box)
    data = serialize_message(scene)
    digest = hashlib.sha256(data).hexdigest()
    return replace(snapshot, scene_cdr=data, scene_content_hash=digest, proposal_scene_hash=digest)
