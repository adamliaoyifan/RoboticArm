"""Object-scoped diffs for repository scene writers, not ROS access control.

External writers remain possible. Complete preparation/execution scene checks
must still detect an unexpected modification before granting motion authority.
"""


def require_scene_scope(scene, *, allowed_world=(), allowed_attached=(), allow_acm=False):
    if not scene.is_diff or not scene.robot_state.is_diff:
        raise ValueError('SCENE_WRITE_REQUIRES_DIFF')
    world=[obj.id for obj in scene.world.collision_objects]
    attached=[obj.object.id for obj in scene.robot_state.attached_collision_objects]
    if len(world)!=len(set(world)) or len(attached)!=len(set(attached)):
        raise ValueError('SCENE_WRITE_DUPLICATE_ID')
    if set(world)-set(allowed_world) or set(attached)-set(allowed_attached):
        raise ValueError('SCENE_WRITE_OUTSIDE_OWNERSHIP')
    if scene.world.octomap.octomap.data:
        raise ValueError('SCENE_WRITE_OCTOMAP_NOT_OWNED')
    if (scene.allowed_collision_matrix.entry_names or scene.allowed_collision_matrix.default_entry_names) and not allow_acm:
        raise ValueError('SCENE_WRITE_ACM_NOT_OWNED')
    if scene.fixed_frame_transforms or scene.link_padding or scene.link_scale:
        raise ValueError('SCENE_WRITE_CONFIGURATION_NOT_OWNED')
    if scene.robot_state.joint_state.name or scene.robot_state.multi_dof_joint_state.joint_names:
        raise ValueError('SCENE_WRITE_ROBOT_STATE_NOT_OWNED')


def require_acm_scope(before, after, owned_objects):
    """Whole-matrix wire replacement may only change owned payload pairs."""
    from .planning_scene_client import acm_pair_allowed
    names=(set(before.entry_names)|set(after.entry_names)|set(before.default_entry_names)|set(after.default_entry_names))-set(owned_objects)
    for first in names:
        for second in names:
            if acm_pair_allowed(before,first,second)!=acm_pair_allowed(after,first,second):
                raise ValueError('SCENE_WRITE_ACM_OUTSIDE_OWNERSHIP')
    old={name:value for name,value in zip(before.default_entry_names,before.default_entry_values) if name not in owned_objects}
    new={name:value for name,value in zip(after.default_entry_names,after.default_entry_values) if name not in owned_objects}
    if old!=new:raise ValueError('SCENE_WRITE_ACM_DEFAULT_OUTSIDE_OWNERSHIP')
