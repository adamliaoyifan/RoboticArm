"""Plan read-only motion phases against a caller-owned full native scene.

Cartesian proposals retain their straight tool-space path. OMPL connections are
used only for pose targets. Returned paths require independent timed validation;
this module never executes, attaches, changes a map, or grants packing authority.
"""
from dataclasses import dataclass
import hashlib
import math

from scipy.spatial.transform import Rotation, Slerp

from luggage_planning.joint_operation.contracts import JointKnot, OperationLeg, OPERATION_JOINTS
from luggage_planning.joint_operation.polyline_timing import time_parameterize_joint_polyline
from luggage_planning.placement_prior.contracts import Transform, finite_tuple


@dataclass(frozen=True)
class SnapshotMotionPlan:
    legs: tuple
    certificate_ids: tuple
    geometry_digest: str


class SnapshotMotionPlanner:
    def __init__(self, model, ik, connections, checker, certifier, *,
                 velocity_scale, acceleration_scale, cartesian_step_m=.01):
        if not math.isfinite(cartesian_step_m) or not 0 < cartesian_step_m <= .01:
            raise ValueError('BOUNDED_CARTESIAN_STEP_REQUIRED')
        self.model, self.ik, self.connections = model, ik, connections
        self.checker, self.certifier = checker, certifier
        self.velocity_scale, self.acceleration_scale = velocity_scale, acceleration_scale
        self.cartesian_step_m = cartesian_step_m

    def _cartesian(self, snapshot, start, target, *, request_id, deadline, departure=None):
        initial = Transform.from_matrix(self.model.urdf.tcp(list(start), self.model.path))
        distance = math.dist(initial.translation, target.translation)
        rotation = Rotation.from_quat([initial.quaternion_xyzw, target.quaternion_xyzw])
        angle = (rotation[0].inv()*rotation[1]).magnitude()
        count = max(1, math.ceil(distance/self.cartesian_step_m), math.ceil(angle/.02))
        if count > 4096:
            raise ValueError('CARTESIAN_WORK_LIMIT')
        slerp = Slerp([0., 1.], rotation)
        rows = [tuple(start)]
        for index in range(1, count+1):
            fraction = index/count
            xyz = tuple((1-fraction)*a+fraction*b for a,b in zip(initial.translation,target.translation))
            pose = Transform(xyz, tuple(slerp(fraction).as_quat()))
            extra = {}
            if departure is not None:
                from luggage_planning.joint_operation.pickup_departure import pickup_departure
                from moveit_msgs.msg import PlanningScene
                from rclpy.serialization import deserialize_message
                geometry,start_tool,finish_tool,payload_id = departure
                descriptor = pickup_departure(deserialize_message(snapshot.scene_cdr,PlanningScene),
                    geometry,start_tool,finish_tool)
                if descriptor.support_object_id:
                    extra = dict(pickup_departure=descriptor,support_payload_id=payload_id)
            result = self.ik.refine(snapshot,pose,rows[-1],request_id=request_id+':'+str(index),
                deadline=deadline,cancelled=lambda:False,**extra)
            if not result.complete or not result.success:
                raise ValueError('CARTESIAN_IK:'+result.reason)
            goal = finite_tuple(result.joints,6,'Cartesian IK')
            # Subdivide the actual joint interpolation, never wrap its winding.
            steps = max(1,math.ceil(max(abs(a-b) for a,b in zip(rows[-1],goal))/.01))
            if steps > 1000:
                raise ValueError('CARTESIAN_BRANCH_JUMP')
            previous = rows[-1]
            for step in range(1,steps+1):
                q = tuple(a+(b-a)*step/steps for a,b in zip(previous,goal))
                expected = Transform(tuple(a+(b-a)*step/steps for a,b in zip(
                    self._fk(previous).translation,pose.translation)),
                    tuple(Slerp([0.,1.],Rotation.from_quat([
                        self._fk(previous).quaternion_xyzw,pose.quaternion_xyzw]))(step/steps).as_quat()))
                if not self.model.matches(q,expected):
                    raise ValueError('CARTESIAN_INTERPOLATION_DEVIATION')
                rows.append(q)
        if departure is None:
            verdict = self.checker.check(snapshot,tuple(rows),request_id=request_id+':geometry',
                deadline=deadline,cancelled=lambda:False)
            if not verdict.complete or not verdict.valid:
                raise ValueError('CARTESIAN_CHECK:'+verdict.reason)
        # Loaded initial support is checked by the same ordered departure
        # policy in final timed certification, not an unscoped path probe.
        return tuple(rows)

    def _fk(self,q):
        return Transform.from_matrix(self.model.urdf.tcp(list(q),self.model.path))

    def plan(self,snapshot,segments,start,*,request_id,stamp_ns,geometry_digest,
             loaded,deadline,departure=None):
        current = finite_tuple(start,6,'phase start')
        legs,certificates = [],[]
        for index,segment in enumerate(segments):
            p,q = segment.target_pose.position,segment.target_pose.orientation
            target = Transform((p.x,p.y,p.z),(q.x,q.y,q.z,q.w))
            child_id = request_id+':'+str(index)
            if segment.type == 'cartesian':
                rows = self._cartesian(snapshot,current,target,request_id=child_id,deadline=deadline,departure=departure)
            elif segment.type == 'pose_target':
                goal = self.ik.refine(snapshot,target,current,request_id=child_id+':ik',
                    deadline=deadline,cancelled=lambda:False)
                if not goal.complete or not goal.success:
                    raise ValueError('POSE_IK:'+goal.reason)
                connection = self.connections.connect(snapshot,current,goal.joints,
                    request_id=child_id+':connection',deadline=deadline,cancelled=lambda:False)
                if not connection.complete or not connection.success:
                    raise ValueError('POSE_CONNECTION:'+connection.reason)
                rows = connection.positions
            else:
                raise ValueError('PICK_POSE_PROPOSAL_REQUIRED')
            if len(rows)<2 or max(abs(a-b) for a,b in zip(rows[0],current))>1e-8:
                raise ValueError('PHASE_START_MISMATCH')
            vertices,timing = time_parameterize_joint_polyline(rows,self.velocity_scale,self.acceleration_scale)
            knots = tuple(JointKnot(tuple(q),tuple(v),tuple(a),(),round(t*1e9))
                for q,v,a,t in zip(vertices,timing.velocities_rad,timing.accelerations_rad,timing.times_s))
            leg = OperationLeg(segment.name,'carry' if loaded else 'pick',request_id,
                snapshot.scene_revision,stamp_ns,OPERATION_JOINTS,knots)
            digest = hashlib.sha256(repr((snapshot.identity,geometry_digest,leg)).encode()).hexdigest()
            extra = dict(departure=departure) if departure is not None else {}
            certificate = self.certifier.certify(snapshot,leg,digest,deadline=deadline,cancelled=lambda:False,**extra)
            if not certificate.accepted or not certificate.certificate_id:
                raise ValueError('TIMED_CERTIFICATION:'+certificate.reason)
            legs.append(leg);certificates.append(certificate.certificate_id)
            current = tuple(rows[-1])
        if not legs:
            raise ValueError('EMPTY_PICK_PHASE')
        return SnapshotMotionPlan(tuple(legs),tuple(certificates),geometry_digest)
