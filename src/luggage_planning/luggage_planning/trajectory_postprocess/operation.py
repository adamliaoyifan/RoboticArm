"""Optional carry improvement after first certification, before map finalization.

Internal connection spans retain original constraints. Missing provenance skips
optimization; it is never replaced with an unconstrained default. Public plan
and execution interfaces remain unchanged.
"""
from dataclasses import replace
import time
from .bounded import PostprocessBudget
from .native_worker import FrozenPostprocessInput


def leg_message(leg):
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    message = JointTrajectory(joint_names=list(leg.joint_names))
    for knot in leg.knots:
        point = JointTrajectoryPoint(positions=list(knot.positions),
            velocities=list(knot.velocities), accelerations=list(knot.accelerations))
        point.time_from_start.sec, point.time_from_start.nanosec = divmod(knot.time_from_start_ns, 10**9)
        message.points.append(point)
    return message


def replace_leg(original, message):
    from luggage_planning.joint_operation.contracts import JointKnot
    if tuple(message.joint_names) != original.joint_names or len(message.points)<2:
        raise ValueError('POSTPROCESS_JOINT_ORDER_OR_POINTS')
    if (tuple(message.points[0].positions) != original.knots[0].positions or
            tuple(message.points[-1].positions) != original.knots[-1].positions):
        raise ValueError('POSTPROCESS_ENDPOINT_CHANGED')
    return replace(original, knots=tuple(JointKnot(tuple(p.positions),tuple(p.velocities),
        tuple(p.accelerations),(),p.time_from_start.sec*10**9+p.time_from_start.nanosec)
        for p in message.points))


def span_indices(leg, spans):
    """Map ordered exact boundaries to knots, rejecting gaps/ambiguous evidence."""
    if not spans:
        raise ValueError('POSTPROCESS_CONSTRAINT_PROVENANCE_MISSING')
    rows = tuple(k.positions for k in leg.knots)
    cursor, anchors, constraints = 0, [], []
    for span in spans:
        if span.start != rows[cursor] or type(span.constraints_cdr) is not bytes or not span.constraints_cdr:
            raise ValueError('POSTPROCESS_CONSTRAINT_SPAN_GAP')
        matches = [i for i in range(cursor+1, len(rows)) if rows[i] == span.end]
        if not matches:
            raise ValueError('POSTPROCESS_CONSTRAINT_BOUNDARY_MISSING')
        cursor = matches[0]
        anchors.append(cursor)
        constraints.append(span.constraints_cdr)
    if cursor != len(rows)-1:
        raise ValueError('POSTPROCESS_CONSTRAINT_SPAN_INCOMPLETE')
    return tuple(anchors[:-1]), tuple(constraints)


class CarryPostprocessor:
    def __init__(self, worker, robot_xml, semantic_xml, certification):
        self.worker, self.robot_xml, self.semantic_xml = worker, robot_xml, semantic_xml
        self.certification = certification

    def improve(self, plan, candidate, spans, *, deadline, cancelled, current, trace):
        from rclpy.serialization import serialize_message, deserialize_message
        from trajectory_msgs.msg import JointTrajectory
        from luggage_planning.joint_operation.contracts import seal_operation_plan
        from luggage_planning.joint_operation.planner import certificate_matches
        started = time.monotonic()
        carry = plan.legs[3]
        def generate(limit):
            # Conversion and exact span materialization are generation work,
            # included in both the deadline and the net-cost measurement.
            anchors, constraints = span_indices(carry, spans)
            frozen = FrozenPostprocessInput(self.robot_xml, self.semantic_xml,
                candidate.scenes.carry.scene_cdr, constraints, serialize_message(leg_message(carry)),
                anchors, min(self.certification.velocity_limits), min(self.certification.acceleration_limits))
            data = self.worker.generate(frozen, deadline=limit, cancelled=cancelled)
            if data is None:
                return None
            leg = replace_leg(carry, deserialize_message(data, JointTrajectory))
            return seal_operation_plan(replace(plan, legs=(*plan.legs[:3],leg,*plan.legs[4:]),
                certificate_id='pending-native-certification',plan_digest=''))
        def certify(draft, limit):
            result = self.certification.certify(draft, candidate, deadline=limit,
                                               cancelled=cancelled, query_budget_s=5.)
            trace.append(('carry_postprocess_certification', result.passed, result.reason))
            return result if certificate_matches(result, draft, candidate) else None
        result = PostprocessBudget(15.).improve(plan, plan.certificate_id,
            original_duration_s=carry.knots[-1].time_from_start_ns/1e9,
            per_call_s=15., generation_s=10., deadline=deadline, cancelled=cancelled,
            current=lambda:current(min(deadline,started+15.)), generate=generate, certify=certify,
            duration=lambda draft:draft.legs[3].knots[-1].time_from_start_ns/1e9)
        trace.append(('carry_postprocess', self.worker.backend, result.reason,
                      result.elapsed_s, result.adopted))
        if result.adopted:
            return seal_operation_plan(replace(result.trajectory,
                certificate_id=result.certificate.certificate_id, plan_digest=''))
        return result.trajectory
