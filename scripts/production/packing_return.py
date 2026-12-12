"""Certify an explicitly requested, pinned empty-tool route on a fresh private post-release scene."""
from hashlib import sha256
import json
import time

import numpy as np
from luggage_description.frame_sequence_contracts import validate_joint_trajectory
from luggage_msgs.srv import ValidateRouteV2
from luggage_planning.joint_operation.certification import _valid_response, _wire_leg, _wire_sample_count
from luggage_planning.joint_operation.contracts import OPERATION_JOINTS, JointKnot, OperationLeg
from luggage_planning.motion.certification_sampling import MAX_CERT_SAMPLE_DT_NS
from luggage_planning.motion.trajectory_timing import cartesian_joint_limits
from moveit_msgs.msg import PlanningScene
from rclpy.serialization import deserialize_message, serialize_message


def same_joints(measured, target):
    a, b = np.asarray(measured, dtype=float), np.asarray(target, dtype=float)
    return bool(a.shape == b.shape == (6,) and np.isfinite([a, b]).all()
                and np.allclose(a, b, atol=1e-5, rtol=0))


def return_request(raw, measured, target, plan, snapshot, stamp_ns, deadline, scales):
    data = json.loads(raw)
    leg = OperationLeg('return', 'retreat', plan.identity.request_id + ':return', snapshot.scene_revision,
        stamp_ns, data['joint_names'], tuple(JointKnot(**point) for point in data['knots']))
    validate_joint_trajectory(leg.trajectory_record(), snapshot.scene_revision)
    if (leg.joint_names != OPERATION_JOINTS or len(leg.knots) < 2
            or leg.knots[0].time_from_start_ns != 0 or _wire_sample_count(leg) > 50000
            or not same_joints(leg.knots[0].positions, measured)
            or not same_joints(leg.knots[-1].positions, target)
            or any(len(k.velocities) != 6 or len(k.accelerations) != 6 or k.effort for k in leg.knots)
            or any(any(k.velocities) or any(k.accelerations) for k in (leg.knots[0], leg.knots[-1]))):
        raise ValueError('INVALID_EMPTY_RETURN_TRAJECTORY')
    scene = deserialize_message(snapshot.scene_cdr, PlanningScene)
    if (scene.is_diff or scene.robot_state.is_diff or scene.robot_state.attached_collision_objects
            or snapshot.model_hash != plan.identity.model_sha256):
        raise ValueError('EMPTY_RETURN_SCENE_REQUIRED')
    wire = _wire_leg(leg)
    wire.load_state_index = 0
    velocity, acceleration = cartesian_joint_limits(*scales)
    budget = deadline - time.monotonic()
    if budget <= 0:
        raise TimeoutError('RETURN_CERTIFICATION_DEADLINE')
    return ValidateRouteV2.Request(request_id=leg.trajectory_request_id, scene_revision=snapshot.scene_revision,
        route_digest=sha256(plan.plan_digest.encode() + raw).hexdigest(), scene_digest=snapshot.scene_content_hash,
        load_state_scenes=[scene], max_sample_dt_ns=float(MAX_CERT_SAMPLE_DT_NS), max_sample_step_m=.01,
        joint_velocity_limits=[velocity]*6, joint_acceleration_limits=[acceleration]*6,
        distance_stride=1, budget_s=budget, legs=[wire])


def certify_return(ports, plan, result, deadline, pinned):
    observer = ports.observer
    measured = result['feedback'][-1]['measured_rad']
    target = ports.scenario['pickup_joints_rad']
    if same_joints(measured, target):
        observer.require_current(deadline)
        return None
    if ports.arrival.get('authorize_return') is not True:
        raise ValueError('EXPLICIT_RETURN_AUTHORIZATION_REQUIRED')
    raw = pinned(ports.arrival['return_trajectory'])
    stamp = observer.captured.source.last_integrated_stamp_ns
    request = return_request(raw, measured, target, plan, observer.snapshot, stamp, deadline, observer.scales)
    (ports.folder/'return_request.cdr').write_bytes(serialize_message(request))
    response = ports._call(observer.route, request, deadline)
    evidence = serialize_message(response)
    (ports.folder/'return_response.cdr').write_bytes(evidence)
    refusal = _valid_response(response, request, plan.identity.model_sha256)
    if refusal:
        raise ValueError(refusal)
    observer.require_current(deadline)
    [leg] = request.legs
    return dict(world=ports.world, request_id=plan.identity.request_id, plan_digest=plan.plan_digest,
        model_sha256=plan.identity.model_sha256, scene_digest=request.scene_digest, route_digest=request.route_digest,
        certificate_sha256=sha256(evidence).hexdigest(), control_sha256=result['control_sha256'],
        pickup_joints_rad=target, sample_times_ns=list(leg.sample_times_ns),
        sample_positions_flat=list(leg.sample_positions_flat))
