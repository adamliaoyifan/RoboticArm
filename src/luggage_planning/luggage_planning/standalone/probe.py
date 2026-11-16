"""ProbeMotionSegmentV2: actual O/full-scene planning without any effects."""
import hashlib
import math
import threading
import time

from luggage_mapping.source import map_source_to_message
from luggage_description.payload_geometry.transport import geometry_from_message
from luggage_planning.joint_operation.contracts import JointKnot, OperationLeg, OPERATION_JOINTS
from luggage_planning.motion.motion_frame_adapters import record_from_message, segment_namespace
from luggage_planning.motion.motion_frame_contracts import admit_motion_segment
from luggage_planning.motion.motion_v2_service import execution_context
from luggage_planning.planning_contract.attachment import UNLOADED_ATTACHMENT_DIGEST
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.standalone.context import ReadOnlyPlanningContext, requested_source, scene_joints
from luggage_planning.standalone.payload_scene import phase_scene
from luggage_planning.standalone.ports import motion_planner


class IndependentProbeService:
    def __init__(self, node, scene_config, *, record):
        self.context = ReadOnlyPlanningContext(node, scene_config, record=record)
        self.planner = motion_planner(self.context, record=record)
        self.record = record
        self.lock = threading.Lock()

    def handle(self, request, response):
        if not self.lock.acquire(blocking=False):
            response.message = 'INDEPENDENT_PROBE_BUSY'
            return response
        try:
            self.record('independent_probe_request', request)
            if not math.isfinite(request.budget_s) or not 0 < request.budget_s <= 300:
                raise ValueError('BOUNDED_PROBE_BUDGET_REQUIRED')
            deadline = time.monotonic()+request.budget_s
            message = request.segment
            admitted = admit_motion_segment(record_from_message(message),
                execution_context(message, message.scene_revision))
            source = requested_source(request.map_source, required=False)
            geometry = geometry_from_message(request.geometry) if request.geometry.geometry_digest else None
            captured, baseline, snapshot, query = self.context.capture(request_id=message.request_id,
                scene_revision=message.scene_revision, deadline=deadline, expected_source=source)
            start, stamp = scene_joints(baseline)
            loaded = bool(baseline.robot_state.attached_collision_objects)
            if loaded and geometry is None:
                raise ValueError('ACTUAL_ATTACHMENT_GEOMETRY_REQUIRED')
            if not loaded and geometry is not None:
                raise ValueError('UNLOADED_PROBE_HAS_ATTACHMENT_GEOMETRY')
            digest = UNLOADED_ATTACHMENT_DIGEST
            if loaded:
                tool = Transform.from_matrix(self.context.model.urdf.tcp(list(start), self.context.model.path))
                world_box = tool.compose(Transform(geometry.t_tool_box_translation, geometry.t_tool_box_quaternion_xyzw))
                snapshot = phase_scene(snapshot, geometry=geometry, world_box=world_box, loaded=True)
                digest = geometry.digest()
            if admitted.segment_type == 'joint_path':
                if tuple(admitted.joint_names) != OPERATION_JOINTS:
                    raise ValueError('CANONICAL_PROBE_JOINTS_REQUIRED')
                knots = tuple(JointKnot(tuple(row['positions']), tuple(row['velocities']),
                    tuple(row['accelerations']), tuple(row['effort']), row['time_from_start_ns'])
                    for row in admitted.joint_points)
                leg = OperationLeg(admitted.name, 'carry' if loaded else 'pick', message.request_id,
                    message.scene_revision, stamp, OPERATION_JOINTS, knots)
                cert = self.planner.certifier.certify(snapshot, leg,
                    hashlib.sha256(repr((snapshot.identity,digest,leg)).encode()).hexdigest(),
                    deadline=deadline, cancelled=lambda:False)
                if not cert.accepted or not cert.certificate_id:
                    raise ValueError('PROBE_CERTIFICATION:'+cert.reason)
                certificate = cert.certificate_id
            else:
                segment = segment_namespace(admitted)
                if segment.waypoints:
                    raise ValueError('SINGLE_TARGET_PROBE_REQUIRED')
                plan = self.planner.plan(snapshot, [segment], start, request_id=message.request_id,
                    stamp_ns=stamp, geometry_digest=digest, loaded=loaded, deadline=deadline)
                certificate = plan.certificate_ids[0]
            self.context.recheck(captured, baseline, query, deadline)
            response.success = response.ik_ok = True
            response.fraction = 1.
            response.message = 'INDEPENDENT_PROBE_CERTIFIED'
            response.map_source = map_source_to_message(captured.source)
            response.geometry_digest, response.certificate_id = digest, certificate
        except Exception as error:
            response.success = response.ik_ok = False
            response.fraction = 0.
            response.message = str(error)
        finally:
            try:
                self.record('independent_probe_response', response)
            finally:
                self.lock.release()
        return response
