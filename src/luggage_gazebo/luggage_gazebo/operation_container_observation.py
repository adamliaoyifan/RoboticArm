"""Transport adapter for qualified container needs; actual motion stays guarded."""
import json
import time
from types import SimpleNamespace

from luggage_gazebo.startup_observation import APERTURE_VIEW
from luggage_planning.joint_operation.container_observation import ContainerObservationRecovery


def measured_pickup_guard(detection, message):
    """Request-local obstacle from the same measured domain, never spawn data."""
    from luggage_perception.ros_suction_domain import domain_from_message, require_matching_detection
    from moveit_msgs.msg import CollisionObject
    from shape_msgs.msg import SolidPrimitive
    record = domain_from_message(message)
    require_matching_detection(record, detection, generation=record.generation,
                               contact_model_hash=record.contact_model_hash)
    if record.frame_id != 'world':
        raise ValueError('CONTAINER_VIEW_PICKUP_WORLD_FRAME_REQUIRED')
    obstacle = CollisionObject(id='diagnostic-container-view-pickup', operation=CollisionObject.ADD)
    obstacle.header.frame_id = 'world'
    obstacle.pose.orientation.w = 1.
    obstacle.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(record.box_wdh))]
    obstacle.primitive_poses = [message.box_pose_world]
    return obstacle


def recover_container(preparation, initial, allowance, max_views, *, task_mode):
    host = preparation.host
    current_observation = [initial.detection, initial.domain]
    def pickup_guard():
        return measured_pickup_guard(*current_observation)

    def prepare(detection, domain, deadline):
        current_observation[:] = [detection, domain]
        return preparation.prepare_on_map(detection, domain, task_mode=task_mode, deadline=deadline)
    def capture(deadline):
        validity = host.map_session.validity(deadline=deadline, stage='container_recovery_validity')
        return host.map_port.capture(scene_revision=host.launch['scene_revision'],
            request_id=initial.request.request_id+'-container-observation',
            expected_epoch=validity.epoch, expected_revision=None, deadline=deadline, require_latest=False)

    def view(need, snapshot, keys, deadline):
        # This context retains exactly the bound current snapshot and ROI.
        # The existing MoveGroup guard excludes the entire unknown interior.
        context = SimpleNamespace(epoch=int(snapshot.source.epoch), snapshot=snapshot, target_keys=keys)
        host.observe_pose(APERTURE_VIEW, protect_unknown_interior=True,
                          initialization=context, deadline=deadline, extra_collision_objects=(pickup_guard(),))

    ports = SimpleNamespace(capture=capture, view=view,
        return_pick=lambda deadline: host.observe_pose(host.launch['resolved']['observe_pose_name'],
            require_uld_observation=False, protect_unknown_interior=True, deadline=deadline, extra_collision_objects=(pickup_guard(),)),
        observe=lambda deadline: preparation.observe(deadline=deadline,
            after_stamp_ns=host.get_clock().now().nanoseconds),
        prepare=prepare)
    recovery = ContainerObservationRecovery(ports, allowance, max_views=max_views,
        record=lambda detail:host.record('container_observation_progress.json',json.dumps(detail).encode()),
        clock=time.monotonic, tried=preparation.container_tried)
    return recovery.run(initial, task_id=host.pickup_task_id,
                        may_have_payload=not getattr(host, 'prepick_safe_empty', False))
