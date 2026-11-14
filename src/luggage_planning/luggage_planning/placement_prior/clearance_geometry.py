"""Read-only projections for cheap placement hints, never collision authority."""
import numpy as np

from luggage_description.frame_transforms import rotate_vector
from luggage_planning.placement_prior.contracts import Transform


def projected_half_extents(dimensions, quaternion):
    rotation = np.column_stack([rotate_vector(quaternion, axis)
        for axis in ((1., 0., 0.), (0., 1., 0.), (0., 0., 1.))])
    return np.abs(rotation) @ (np.asarray(dimensions) / 2)


def scene_box_bounds(snapshot, *, pickup_object_id):
    """Container AABBs of existing non-O world boxes, with no added padding.

    O already has a same-source native-grid query. Meshes, attached objects and
    unsupported frames remain in the complete native scene; this optional hint
    does not claim to cover them. Compose MoveIt's object and primitive poses.
    """
    from moveit_msgs.msg import PlanningScene
    from shape_msgs.msg import SolidPrimitive
    from rclpy.serialization import deserialize_message
    from luggage_planning.placement_prior.snapshot import COLUMN_PREFIX

    def pose(message, *, legacy_object=False):
        p, q = message.position, message.orientation
        xyz, quat = (p.x, p.y, p.z), (q.x, q.y, q.z, q.w)
        if legacy_object and xyz == (0., 0., 0.) and quat == (0., 0., 0., 0.):
            quat = (0., 0., 0., 1.)
        return Transform(xyz, quat)

    scene = deserialize_message(snapshot.scene_cdr, PlanningScene)
    container_from_world = snapshot.world_from_container.inverse()
    result = []
    for obj in scene.world.collision_objects:
        if obj.id == pickup_object_id or obj.id.startswith(COLUMN_PREFIX):
            continue
        if obj.header.frame_id not in ('world', 'container_link'):
            continue
        if len(obj.primitives) != len(obj.primitive_poses):
            continue
        container_from_object = pose(obj.pose, legacy_object=True)
        if obj.header.frame_id == 'world':
            container_from_object = container_from_world.compose(container_from_object)
        for shape, primitive_pose in zip(obj.primitives, obj.primitive_poses):
            if shape.type != SolidPrimitive.BOX or len(shape.dimensions) != 3:
                continue
            transform = container_from_object.compose(pose(primitive_pose))
            half = projected_half_extents(shape.dimensions, transform.quaternion_xyzw)
            center = np.asarray(transform.translation)
            result.append((tuple(center-half), tuple(center+half)))
    return tuple(result)
