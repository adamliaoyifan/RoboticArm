"""Shared frozen-trajectory certification for offline postprocess campaigns.

The certifier owns native_busy: a timed-out RPC remains busy so a driver cannot
dispatch another native request with uncertain completion.
"""
from dataclasses import dataclass
import hashlib
import time
from typing import Callable


@dataclass
class OfflineTrajectoryCertifier:
    original_request: bytes
    original: object
    anchors: tuple
    identity: dict
    is_view: bool
    case: str
    record: Callable[[str, bytes, list], None]
    client: object
    executor: object
    native_busy: bool = False

    def certify(self, data, limit, records, label):
        from rclpy.serialization import deserialize_message as decode, serialize_message as encode
        from trajectory_msgs.msg import JointTrajectory
        from luggage_msgs.srv import ValidateRouteV2
        from luggage_planning.joint_operation.certification import _wire_leg, _valid_response
        from luggage_planning.joint_operation.contracts import OperationLeg, JointKnot
        began = time.monotonic()
        request = decode(self.original_request, ValidateRouteV2.Request)
        if data is not None:
            trajectory = decode(data, JointTrajectory)
            if trajectory.joint_names != self.original.joint_names:
                raise ValueError('JOINT_ORDER_CHANGED')
            required = [self.original.points[i].positions for i in [0, *self.anchors, len(self.original.points) - 1]]
            cursor = 0
            for q in required:
                while cursor < len(trajectory.points) and trajectory.points[cursor].positions != q:
                    cursor += 1
                if cursor == len(trajectory.points):
                    raise ValueError('REQUIRED_ANCHOR_CHANGED')
                cursor += 1
            target = request.legs[self.identity['leg_index']]
            knots = tuple(
                JointKnot(tuple(point.positions), tuple(point.velocities),
                          tuple(point.accelerations), (),
                          point.time_from_start.sec * 10**9 + point.time_from_start.nanosec)
                for point in trajectory.points)
            leg = OperationLeg(
                target.edge_id, 'retreat' if self.is_view else 'carry',
                'offline', 'frozen', 1, tuple(trajectory.joint_names), knots)
            wire = _wire_leg(leg)
            target.knots = wire.knots
            target.n_samples = wire.n_samples
            target.sample_times_ns = wire.sample_times_ns
            target.sample_positions_flat = wire.sample_positions_flat
            request.route_digest = hashlib.sha256(b''.join((encode(x) for x in request.legs))).hexdigest()
        request.request_id = 'postprocess_matrix_' + self.case + '_' + label
        remaining = limit - time.monotonic()
        if remaining <= 0:
            return None
        request.budget_s = remaining
        self.record(label + '_request', encode(request), records)
        future = self.client.call_async(request)
        self.native_busy = True
        self.executor.spin_until_future_complete(future, timeout_sec=max(0.0, limit - time.monotonic()))
        if not future.done():
            self.client.remove_pending_request(future)
            raise TimeoutError('NATIVE_RPC_DEADLINE_NO_OVERLAPPING_DISPATCH')
        self.native_busy = False
        response = future.result()
        self.record(label + '_response', encode(response), records)
        reason = _valid_response(response, request, self.identity['model_sha256'])
        records.append(dict(name=label + '_certification', elapsed_s=time.monotonic() - began, reason=reason or 'NATIVE_VALID', native_detail=response.detail))
        return None if reason or time.monotonic() >= limit else hashlib.sha256(encode(response)).hexdigest()
