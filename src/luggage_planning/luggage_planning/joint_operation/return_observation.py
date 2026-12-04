"""Shared return-observation motion boundary for simulation and hardware adapters.

This runtime owns only temporary OCC/pickup collision objects. Published cargo
is validated by build_private_snapshot and never removed here. On uncertain
motion completion the temporary scene remains in place for explicit recovery.
The caller owns authorization, controller serialization and the box deadline.
"""
from dataclasses import dataclass
from typing import Callable, Mapping
import math
import time
from rclpy.serialization import deserialize_message
from moveit_msgs.msg import PlanningScene, CollisionObject
from moveit_msgs.srv import ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive
from luggage_planning.placement_prior.snapshot import build_private_snapshot, COLUMN_PREFIX
from luggage_planning.placement_prior.contracts import Transform


@dataclass(frozen=True)
class ReturnObservationPorts:
    map_session: object
    map_port: object
    read_scene: Callable
    apply_scene: Callable
    observe_pose: Callable
    scene_revision: str
    model_sha256: str
    world_from_container: Transform
    collision_policy: Mapping
    observe_pose_name: str
    deadline: float | None = None
    clock: Callable = time.monotonic


def return_to_pick_observation(ports, plan, *, pickup_present=True):
    deadline=ports.deadline
    options={} if deadline is None else dict(deadline=deadline)
    if deadline is not None and ports.clock()>=deadline:raise TimeoutError('BOX_EXECUTION_BUDGET_EXHAUSTED')
    validity=ports.map_session.validity(stage='return_view_validity',**options)
    captured=ports.map_port.capture(scene_revision=ports.scene_revision,
        request_id='return-pick-view',expected_epoch=validity.epoch,
        expected_revision=None,deadline=min(ports.clock()+15.,deadline if deadline is not None else math.inf),require_latest=False)
    baseline=ports.read_scene('return_view_baseline',**options).scene
    if any(obj.id.startswith(COLUMN_PREFIX) for obj in baseline.world.collision_objects):
        raise RuntimeError('OBSERVATION_OCC_NAMESPACE_ALREADY_OWNED')
    snapshot=build_private_snapshot(captured.surface,baseline,ports.model_sha256,ports.world_from_container,
        volume=captured.volume,**ports.collision_policy)
    private=deserialize_message(snapshot.scene_cdr,PlanningScene)
    objects=[obj for obj in private.world.collision_objects if obj.id.startswith(COLUMN_PREFIX)]
    pickup=CollisionObject(id='diagnostic-return-pickup',operation=CollisionObject.ADD)
    pickup.header.frame_id='world'
    if any(obj.id==pickup.id for obj in baseline.world.collision_objects):
        raise RuntimeError('OBSERVATION_PICKUP_NAMESPACE_ALREADY_OWNED')
    if pickup_present:
        pickup.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,
            dimensions=list(plan.predicted_attachment.measured_dimensions_wdh))]
        pickup.primitive_poses=[plan.world_from_pick_box]
        objects.append(pickup)
    diff=PlanningScene(is_diff=True);diff.robot_state.is_diff=True
    diff.world.collision_objects=objects
    from luggage_planning.motion.scene_write_scope import require_scene_scope
    require_scene_scope(diff,allowed_world={obj.id for obj in objects})
    applied=ports.apply_scene(ApplyPlanningScene.Request(scene=diff),'return_view_apply_o',**options)
    if not applied.success:raise RuntimeError('OBSERVATION_OCC_APPLY_REFUSED')
    ports.observe_pose(ports.observe_pose_name,require_uld_observation=False,**options)
    # observe_pose only returns on an acknowledged successful terminal action.
    remove=PlanningScene(is_diff=True);remove.robot_state.is_diff=True
    remove.world.collision_objects=[CollisionObject(id=obj.id,operation=CollisionObject.REMOVE)
                                    for obj in objects]
    require_scene_scope(remove,allowed_world={obj.id for obj in objects})
    if not ports.apply_scene(ApplyPlanningScene.Request(scene=remove),'return_view_remove_o',**options).success:
        raise RuntimeError('OBSERVATION_OCC_CLEANUP_REFUSED')

