"""Native full-scene checking of geometric proposals, without motion authority.

Linear knots expose every dense joint row to ValidateRouteV2. Artificial knot
times only define interpolation: derivative limits are explicitly disabled.
The final timed whole-operation certifier remains mandatory.
"""
from dataclasses import dataclass, field
import hashlib
import json
import math
import threading
import time

from luggage_planning.joint_operation.contracts import OPERATION_JOINTS
from luggage_planning.motion.certification_sampling import MAX_CERT_SAMPLE_DT_NS


@dataclass(frozen=True)
class GeometricCheck:
    valid: bool
    complete: bool
    reason: str
    first_invalid_index: int = -1
    checked_states: int = 0


def geometric_check_request(snapshot, rows, *, request_id, budget_s):
    from luggage_msgs.msg import RouteLegV2
    from luggage_msgs.srv import ValidateRouteV2
    from moveit_msgs.msg import PlanningScene
    from trajectory_msgs.msg import JointTrajectoryPoint
    from rclpy.serialization import deserialize_message, serialize_message
    from luggage_planning.placement_prior.contracts import Snapshot
    from luggage_planning.joint_operation.planner import geometric_rows
    if type(snapshot) is not Snapshot:
        raise ValueError('ORIGINAL_SNAPSHOT_REQUIRED')
    rows = geometric_rows(rows)
    if (not isinstance(request_id, str) or not request_id.strip()
            or not math.isfinite(budget_s) or budget_s <= 0
            or len(rows) > 50000
            or any(max(abs(a-b) for a,b in zip(left,right)) > .01+1e-10
                   for left,right in zip(rows, rows[1:]))):
        raise ValueError('INVALID_GEOMETRIC_CHECK_INPUT')
    scene = deserialize_message(snapshot.scene_cdr, PlanningScene)
    if scene.is_diff:
        raise ValueError('GEOMETRIC_CHECK_REQUIRES_FULL_SCENE')
    leg = RouteLegV2(edge_id=request_id, edge_class='GEOMETRIC_PROPOSAL', carrying=True,
        joint_names=list(OPERATION_JOINTS), n_samples=len(rows))
    leg.knots.joint_names = list(OPERATION_JOINTS)
    leg.sample_times_ns = [float(i*MAX_CERT_SAMPLE_DT_NS) for i in range(len(rows))]
    leg.sample_positions_flat = [float(v) for row in rows for v in row]
    for i,row in enumerate(rows):
        knot = JointTrajectoryPoint(positions=list(row))
        knot.time_from_start.sec, knot.time_from_start.nanosec = divmod(
            i*MAX_CERT_SAMPLE_DT_NS, 10**9)
        leg.knots.points.append(knot)
    return ValidateRouteV2.Request(request_id=request_id, scene_revision=snapshot.scene_revision,
        route_digest=hashlib.sha256(serialize_message(leg)).hexdigest(),
        scene_digest=hashlib.sha256(snapshot.scene_cdr).hexdigest(),
        load_state_scenes=[scene], max_sample_dt_ns=float(MAX_CERT_SAMPLE_DT_NS),
        max_sample_step_m=0., joint_velocity_limits=[0.]*6,
        joint_acceleration_limits=[0.]*6, distance_stride=len(rows),
        budget_s=float(budget_s), legs=[leg])


def geometric_check_response(response, request, model_hash):
    """Only a fully bound terminal COLLISION provides a certified prefix."""
    def refused(reason): return GeometricCheck(False, False, reason)
    if ((response.request_id, response.route_digest, response.scene_digest,
         response.model_sha256) != (request.request_id, 'GEOMETRIC_ONLY/'+request.route_digest,
                                   request.scene_digest, model_hash)):
        return refused('GEOMETRIC_CHECK_IDENTITY_MISMATCH')
    if response.result != 0:
        return refused('GEOMETRIC_CHECK_NATIVE_REFUSED:'+str(response.result))
    if len(response.leg_results) != 1:
        return refused('GEOMETRIC_CHECK_INCOMPLETE')
    result, leg = response.leg_results[0], request.legs[0]
    if (result.edge_id != leg.edge_id or result.n_samples != leg.n_samples
            or len(result.min_distance_m) != leg.n_samples or result.support_contacts):
        return refused('GEOMETRIC_CHECK_INVALID_LEG')
    if response.all_valid and result.valid and not result.reason:
        if (result.first_invalid_sample != leg.n_samples or result.contacts
                or not result.min_distance_m or math.isnan(result.min_distance_m[0])
                or any(not math.isnan(v) and v <= 0 for v in result.min_distance_m)):
            return refused('GEOMETRIC_CHECK_INVALID_CLEARANCE')
        return GeometricCheck(True, True, 'GEOMETRIC_VALID', checked_states=leg.n_samples)
    if (not response.all_valid and not result.valid and result.reason == 'COLLISION'
            and result.first_invalid_sample < leg.n_samples and result.contacts):
        index = int(result.first_invalid_sample)
        return GeometricCheck(False, True, 'COLLISION', index, index+1)
    return refused('GEOMETRIC_CHECK_REFUSED:'+result.reason)


@dataclass
class _CheckCompletion:
    ready: threading.Event = field(default_factory=threading.Event)
    response: object = None
    error: object = None


class NativeGeometricPathCheck:
    def __init__(self, node, *, recorder=None, max_query_s=2.):
        from luggage_msgs.srv import ValidateRouteV2
        if not math.isfinite(max_query_s) or not 0 < max_query_s <= 10:
            raise ValueError('max_query_s must be in (0,10]')
        self.client = node.create_client(ValidateRouteV2, '/validate_geometric_route_v2')
        self.recorder, self.max_query_s = recorder, float(max_query_s)
        self.inflight, self.logger = None, node.get_logger()
        self.submitted_calls, self.last_request_id = 0, ''

    def _receive(self, future, completion, request_id):
        # A late terminal still has the original request's durable evidence.
        try:
            if future.cancelled():
                raise RuntimeError('GEOMETRIC_CHECK_RPC_CANCELLED')
            completion.response = future.result()
            if self.recorder:
                self.recorder('response', completion.response)
        except Exception as error:
            completion.error = error
            detail = dict(request_id=request_id, exception=type(error).__name__,
                          detail=str(error)[:1024])
            if self.recorder:
                try:
                    self.recorder('error.json', json.dumps(detail).encode())
                except Exception as capture_error:
                    detail['capture_error'] = str(capture_error)[:1024]
            self.logger.error('GEOMETRIC_CHECK_COMPLETION_FAILED:'+json.dumps(detail))
        finally:
            completion.ready.set()

    def check(self, snapshot, rows, *, request_id, deadline, cancelled):
        def refused(reason): return GeometricCheck(False, False, reason)
        if cancelled() or time.monotonic() >= deadline:
            return refused('CANCELLED_OR_DEADLINE')
        if self.inflight is not None and not self.inflight.done():
            return refused('GEOMETRIC_CHECK_BACKEND_BUSY')
        if not self.client.service_is_ready():
            return refused('GEOMETRIC_CHECK_BACKEND_UNAVAILABLE')
        budget = min(self.max_query_s, deadline-time.monotonic())
        if budget <= 0:
            return refused('CANCELLED_OR_DEADLINE')
        request = geometric_check_request(snapshot, rows, request_id=request_id, budget_s=budget)
        if self.recorder:
            self.recorder('request', request)
        completion = _CheckCompletion()
        self.submitted_calls = getattr(self, 'submitted_calls', 0)+1
        self.last_request_id = request.request_id
        future = self.client.call_async(request)
        self.inflight = future
        future.add_done_callback(lambda finished: self._receive(finished, completion, request_id))
        while not completion.ready.wait(min(.01, max(0., deadline-time.monotonic()))):
            if cancelled() or time.monotonic() >= deadline:
                return refused('CANCELLED_OR_DEADLINE')
        if cancelled() or time.monotonic() >= deadline:
            return refused('CANCELLED_OR_DEADLINE')
        if completion.error is not None:
            raise completion.error
        return geometric_check_response(completion.response, request, snapshot.model_hash)
