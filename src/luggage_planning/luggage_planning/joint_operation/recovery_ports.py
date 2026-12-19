"""Measured held-return ports under the original operation's retained owner."""
from dataclasses import asdict,replace
import hashlib
import json
import time

from luggage_planning.joint_operation.recovery_geometry import recovery_candidate,pickup_return_target
from luggage_planning.joint_operation.recovery_planner import HeldReturnPlanner
from luggage_planning.joint_operation.recovery_motion import execute_return_leg
from luggage_planning.joint_operation.safe_skip import RecoveryReceipt
from luggage_planning.placement_prior.contracts import Transform


class HeldRecoveryPorts:
    def __init__(self,skip):
        from luggage_planning.joint_operation.phase_endpoints import NativeOperationPhasePort
        from luggage_planning.joint_operation.connection import NativeSnapshotConnectionPort
        from luggage_planning.joint_operation.single_path_certification import NativeSinglePathCertificationPort
        self.skip,self.parent,self.base=skip,skip.parent,skip.parent.ports
        native=self.base.native
        self.certifier=NativeSinglePathCertificationPort(skip.node,self.base.model,
            velocity_limits=native.velocity_limits,acceleration_limits=native.acceleration_limits,
            max_samples=native.max_samples,recorder=self.parent.record,rpc=self.base.rpc)
        self.phases=NativeOperationPhasePort(skip.node,recorder=lambda name,value:self.parent.record('recovery_'+name,value))
        from rclpy.serialization import serialize_message
        self.connections=NativeSnapshotConnectionPort(skip.node,recorder=lambda name,value:
            self.parent.record('recovery_connection_'+name,value if isinstance(value,bytes) else serialize_message(value)))
        self.planner=HeldReturnPlanner(self.base.model,self.phases,self.connections,self.certifier,
            velocity_scale=float(skip.node.get_parameter('velocity_scale').value),
            acceleration_scale=float(skip.node.get_parameter('acceleration_scale').value),
            hardware=self.base.hardware is not None)

    def record(self,name,value):self.parent.record(name,json.dumps(value,sort_keys=True).encode())

    def capture(self):
        self.base.capture()

    def gate(self, stage):
        # V1 has no independent area authorization. Keep its simulation
        # path, but never allow it to bypass hardware clearance.
        if self.base.hardware is not None:
            from .recovery_clearance import UNAVAILABLE
            raise ValueError(UNAVAILABLE)

    def dispatch(self, index):
        self.skip.checkpoint('RECOVERY_DISPATCH_'+str(index))
        if index == 1:
            self.gate('return_lower')

    def geometry_current(self):
        base=self.base
        if base.geometry is None or base.actual is None or base.provider is None:
            raise ValueError('RECOVERY_MEASURED_ATTACHMENT_UNAVAILABLE')
        base.provider.expire_stale(base.plan.identity.request_id,self.skip.node.get_clock().now().nanoseconds)
        evidence=base.provider.latest_record(base.plan.identity.request_id)
        if evidence.evidence_digest!=base.actual.evidence.digest():raise ValueError('RECOVERY_ATTACHMENT_IDENTITY_CHANGED')
        if self.skip.fresh_vacuum()!=(True,True):raise ValueError('RECOVERY_HELD_STATE_NOT_CONFIRMED')
        return base.geometry

    def source_current(self,snapshot,geometry):
        if not self.base.released:self.geometry_current()
        return self.base.source_current(snapshot,geometry)

    def current_scene(self,plan,index,*,before_release=False):
        from moveit_msgs.msg import PlanningScene
        from rclpy.serialization import deserialize_message
        from luggage_planning.joint_operation.scenes import same_payload_object
        self.capture()
        snapshot=self.base.snapshot
        scene=deserialize_message(snapshot.scene_cdr,PlanningScene)
        target=pickup_return_target(scene,plan.geometry,self.base.plan.world_from_pick_box,
                                    vertical=self.base.vertical)
        if target!=plan.target:raise ValueError('RECOVERY_SUPPORT_TARGET_CHANGED')
        if index<2 or before_release:
            self.geometry_current()
            current_tool=Transform.from_matrix(self.base.model.urdf.tcp(self.base.joints().positions,self.base.model.path))
            candidate,_=recovery_candidate(snapshot,plan.geometry,current_tool,self.base.plan.world_from_pick_box,
                pickup_object_id=self.base.pickup_id,request_id=plan.request_id,vertical=self.base.vertical)
            return candidate.scenes.carry if index<2 else candidate.scenes.retreat
        if scene.robot_state.attached_collision_objects or self.skip.fresh_vacuum()!=(False,False):
            raise ValueError('RECOVERY_RELEASED_EMPTY_STATE_REQUIRED')
        expected=deserialize_message(plan.candidate.scenes.retreat.scene_cdr,PlanningScene)
        expected=[obj for obj in expected.world.collision_objects if obj.id==self.base.pickup_id]
        observed=[obj for obj in scene.world.collision_objects if obj.id==self.base.pickup_id]
        if len(expected)!=1 or len(observed)!=1 or not same_payload_object(expected[0],observed[0]):
            raise ValueError('RECOVERY_RELEASED_WORLD_GEOMETRY_CHANGED')
        return snapshot

    def validate(self,plan,index):
        snapshot=self.current_scene(plan,index)
        request,response=self.certifier.validate(snapshot,plan.legs[index],plan.route_digest,
            deadline=self.skip.deadline,cancelled=self.skip.cancelled)
        return snapshot,request,response

    def release_command(self):
        return self.base.release_vacuum(self.skip.deadline, 'recovery_confirm_release')

    def release(self,plan):
        from moveit_msgs.msg import PlanningScene
        from rclpy.serialization import deserialize_message
        from luggage_planning.joint_operation.scenes import owned_payload_diff
        base=self.base
        self.skip.checkpoint('RECOVERY_VALIDATE_RELEASE_AND_RETREAT')
        scene=self.current_scene(plan,2,before_release=True)
        self.certifier.validate(scene,plan.legs[2],plan.route_digest,
            deadline=self.skip.deadline,cancelled=self.skip.cancelled)
        if not base.model.matches(base.joints().positions,plan.target.world_from_release_tool):
            raise ValueError('RECOVERY_RELEASE_ACTUAL_TOOL_MISMATCH')
        if self.source_current(base.snapshot,plan.geometry) is not True:raise ValueError('RECOVERY_RELEASE_SOURCE_CHANGED')
        self.skip.checkpoint('RECOVERY_RELEASE_PENDING')
        result=self.release_command()
        if result.success is not True:raise ValueError('RECOVERY_RELEASE_REFUSED')
        empty_stamp = self.skip.wait_vacuum((False,False),after=time.monotonic())
        base.released=True
        base.recovery_release=True
        base.released_target=plan.target.world_from_settled_box
        base.release_stamp_ns = empty_stamp if empty_stamp is not None else self.skip.node.get_clock().now().nanoseconds
        self.parent.machine.may_have_payload=False
        desired=deserialize_message(scene.scene_cdr,PlanningScene)
        live=base.scene()
        diff=owned_payload_diff(live,desired,base.pickup_id)
        from luggage_planning.motion.scene_write_scope import require_scene_scope
        require_scene_scope(diff,allowed_world={base.pickup_id},allowed_attached={base.pickup_id},allow_acm=True)
        applied=base.rpc.call(base.apply_client,base.apply_type.Request(scene=diff),self.skip.deadline,'recovery_release_scene')
        if applied.success is not True:raise ValueError('RECOVERY_RELEASE_SCENE_REFUSED')
        base.last_owned_world=[obj for obj in desired.world.collision_objects if obj.id==base.pickup_id]
        self.skip.checkpoint('RECOVERY_RELEASE_CONFIRMED')

    def recover(self,request,safety):
        base=self.base
        geometry=self.geometry_current()
        if base.vertical_policy is not None and (base.vertical is None or not base.check_issued(base.plan)):
            raise ValueError('RECOVERY_VERTICAL_CONTEXT_REQUIRED')
        self.skip.checkpoint('RECOVERY_CAPTURE_CURRENT_INPUTS')
        self.capture()
        sample=base.joints()
        now_ns=self.skip.node.get_clock().now().nanoseconds
        if not sample.stamp_valid or not 0<=now_ns-sample.stamp_ns<=self.parent.motion.max_joint_age_ns:
            raise ValueError('RECOVERY_FRESH_RAW_JOINTS_REQUIRED')
        self.gate('plan')
        plan=self.planner.prepare(base.plan,base.snapshot,geometry,sample.positions,
            request_id=self.skip.handle.request.request_id,robot_state_stamp_ns=sample.stamp_ns,
            pickup_object_id=base.pickup_id,deadline=self.skip.deadline,cancelled=self.skip.cancelled,
            source_current=self.source_current,record=self.record,vertical=base.vertical)
        from luggage_planning.joint_operation.certification import _wire_leg
        for index,leg in enumerate(plan.legs):self.parent.record('recovery_leg_'+str(index),_wire_leg(leg))
        self.record('held_return_plan.json',dict(request_id=plan.request_id,failed_plan_digest=plan.failed_plan_digest,
            route_digest=plan.route_digest,certificate_ids=plan.certificate_ids,deadline=plan.deadline,
            geometry_digest=geometry.digest(),target=asdict(plan.target)))
        for index in range(3):
            if index==2:self.release(plan)
            self.skip.checkpoint('RECOVERY_LEG_'+str(index))
            result=execute_return_leg(self.parent.motion,plan,index,validate_current=self.validate,
                source_current=lambda:self.source_current(base.snapshot,geometry),read_joints=base.joints,
                deadline=self.skip.deadline,cancelled=self.skip.cancelled,
                on_dispatch=self.dispatch)
            self.record('held_return_motion.json',dict(index=index,**asdict(result)))
            if not result.success or not result.terminal:raise ValueError('RECOVERY_MOTION:'+result.reason)
        self.skip.wait_vacuum((False,False),after=time.monotonic())
        self.skip.checkpoint('RECOVERY_RETIRED_EMPTY')
        return RecoveryReceipt(True,plan.route_digest,plan.failed_plan_digest,safety.owner_token,True,True,True,
                               'CURRENT_SCENE_RETURN_RELEASE_AND_RETREAT_CONFIRMED')


class IndependentRecoveryPorts(HeldRecoveryPorts):
    """V2 retains the fixed grasp but acquires new map and scene authority."""

    def capture(self):
        self.base.require_recovery_calibration()
        self.base.capture(require_latest=True)

    def geometry_current(self):
        return self.skip.held_geometry()

    def source_current(self, snapshot, geometry):
        self.base.require_recovery_calibration()
        if not self.base.released:
            if self.geometry_current() != geometry:
                return False
        elif not self.base.recovery_release or self.skip.fresh_vacuum() != (False, False):
            return False
        return self.base.map_and_world_current(snapshot, require_fresh=True)

    def release(self, plan):
        self.parent.motion.confirm_stationary(self.base.joints, self.skip.deadline, self.skip.cancelled)
        super().release(plan)
        # The owned detach deliberately changed the collision world. Bind
        # the retreat's initial source check to that verified new world.
        self.current_scene(plan, 2)

    def release_command(self):
        self.gate('release')
        return self.base.release_vacuum(self.skip.deadline, 'recovery_confirm_release',
                                        before_send=self.skip.before_release)

    def gate(self, stage):
        self.base.require_recovery_calibration()
        self.geometry_current()
        self.skip.authorize_clearance(stage)
