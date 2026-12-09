"""Empty-tool view optimization sharing one five-second allowance per box."""
from .bounded import PostprocessBudget
from .native_worker import FrozenPostprocessInput
from .operation import leg_message, replace_leg, span_indices


class ObservationPostprocessor:
    def __init__(self, worker, robot_xml, semantic_xml):
        self.worker, self.robot_xml, self.semantic_xml = worker, robot_xml, semantic_xml
        self.operation_id = None
        self.budget = None

    def improve(self, leg, original_receipt, spans, *, operation_id, scene_cdr,
                velocity_limit, acceleration_limit, deadline, cancelled, current, certify):
        from rclpy.serialization import serialize_message, deserialize_message
        from trajectory_msgs.msg import JointTrajectory
        if self.operation_id != operation_id:
            self.operation_id = operation_id
            self.budget = PostprocessBudget(5.)
        def generate(limit):
            anchors, constraints = span_indices(leg, spans)
            frozen = FrozenPostprocessInput(self.robot_xml, self.semantic_xml, scene_cdr,
                constraints, serialize_message(leg_message(leg)), anchors, velocity_limit, acceleration_limit)
            data = self.worker.generate(frozen, deadline=limit, cancelled=cancelled)
            return None if data is None else replace_leg(leg, deserialize_message(data, JointTrajectory))
        return self.budget.improve(leg, original_receipt,
            original_duration_s=leg.knots[-1].time_from_start_ns/1e9,
            per_call_s=2., generation_s=1., deadline=deadline, cancelled=cancelled,
            current=current, generate=generate, certify=certify,
            generation_after_current=True,
            duration=lambda candidate:candidate.knots[-1].time_from_start_ns/1e9)
