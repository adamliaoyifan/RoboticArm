"""Single-flight static workspace transaction, bounded before motion readiness.

Only configured static IDs are replaced. A responsive read supplies the live
ACM before one combined geometry/ACM write; no remove/add gap or mutation retry.
"""
import json
import time

from moveit_msgs.msg import CollisionObject, PlanningScene, PlanningSceneComponents

from luggage_description.scene_tf_publisher import rpy_to_quaternion
from luggage_description.scene_tf_config_utils import origin_in_world
from luggage_planning.joint_operation.scene_admission import StaticWorldAdmission
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.motion.planning_scene_client import (
    acm_pair_allowed, build_collision_object, build_mesh_collision_object,
    build_remove_object, set_acm_pair,
)
from luggage_planning.motion.static_workspace import STATIC_BOX_IDS

STATIC_SYNC_TIMEOUT_S = 30.
STATIC_SCENE_READINESS_TIMEOUT_S = 45.
RESPONSIVE_PROBE_TIMEOUT_S = 2.


def sync_static_workspace(client, config, object_id, boxes, mesh, mesh_path,
                          world_frame, deadline, log, *, clock=time.monotonic):
    def remaining():
        return max(0., deadline-clock())

    def stage(name, function):
        began = clock()
        value = function()
        outcome = 'returned' if value is not None else 'unavailable'
        if isinstance(value, tuple):
            outcome = 'confirmed' if value[0] else value[1]
        log('STATIC_SYNC ' + json.dumps(dict(stage=name, elapsed_s=clock()-began,
            remaining_s=remaining(), outcome=outcome)))
        return value

    # Service discovery is not readiness. Probe is read-only; no writes on miss.
    live = stage('responsive_probe', lambda:client.get_scene(
        PlanningSceneComponents.ALLOWED_COLLISION_MATRIX | PlanningSceneComponents.WORLD_OBJECT_NAMES,
        timeout=min(RESPONSIVE_PROBE_TIMEOUT_S, remaining())))
    if live is None or not remaining():
        return False, 'SYNC_STATIC_PROBE_NOT_READY'
    xyz, rpy = origin_in_world(config)
    quat = rpy_to_quaternion(rpy)
    diff = PlanningScene()
    diff.is_diff = True
    diff.robot_state.is_diff = True
    diff.world.collision_objects = [build_mesh_collision_object(
        object_id, xyz, quat, mesh, world_frame, CollisionObject.ADD)]
    enabled = {box.object_id for box in boxes}
    present = {obj.id for obj in live.world.collision_objects}
    diff.world.collision_objects.extend(build_remove_object(name)
        for name in STATIC_BOX_IDS if name in present and name not in enabled)
    diff.world.collision_objects.extend(build_collision_object(box.object_id,
        box.centre_world, box.quaternion_world_xyzw, box.dimensions,
        world_frame, CollisionObject.ADD) for box in boxes)
    pairs = ()
    if 'robot_pedestal' in enabled:
        from luggage_planning.motion.moveit_state_validity import DECLARED_STRUCTURE_PAIRS
        pairs = DECLARED_STRUCTURE_PAIRS
        diff.allowed_collision_matrix = live.allowed_collision_matrix
        for first, second in pairs:
            set_acm_pair(diff.allowed_collision_matrix, first, second, True)
    if not remaining():
        return False, 'SYNC_STATIC_PROBE_NOT_READY'
    try:
        from .scene_write_scope import require_scene_scope
        require_scene_scope(diff,allowed_world=set(STATIC_BOX_IDS)|{object_id},allow_acm=True)
        ok, message = stage('apply_owned_diff', lambda:client.apply_diff(diff, timeout=remaining()))
    except Exception as error:
        # An RPC exception does not establish nonexecution at the receiver.
        return False, 'SYNC_STATIC_WRITE_UNCONFIRMED:' + repr(error)
    if not ok:
        return False, 'SYNC_STATIC_WRITE_UNCONFIRMED:' + message
    try:
        verified = stage('verify', lambda:client.get_scene(
            PlanningSceneComponents.WORLD_OBJECT_GEOMETRY | PlanningSceneComponents.ALLOWED_COLLISION_MATRIX,
            timeout=remaining())) if remaining() else None
        if verified is None or not remaining():
            raise ValueError('deadline_or_missing_scene')
        StaticWorldAdmission(config, Transform(tuple(xyz), tuple(quat)), mesh_path=mesh_path).admit(verified)
        if verified.is_diff:
            raise ValueError('scene_diff')
        if any(obj.id in set(STATIC_BOX_IDS)-enabled for obj in verified.world.collision_objects):
            raise ValueError('disabled_owned_box_remains')
        if not all(acm_pair_allowed(verified.allowed_collision_matrix, a, b) for a,b in pairs):
            raise ValueError('declared_structure_acm_missing')
        if not remaining():
            raise ValueError('verification_deadline_exhausted')
    except Exception as error:
        return False, 'SYNC_STATIC_VERIFY_FAILED:' + str(error)
    return True, 'static scene synced (%s, %d triangles)' % (object_id, len(mesh.triangles))
