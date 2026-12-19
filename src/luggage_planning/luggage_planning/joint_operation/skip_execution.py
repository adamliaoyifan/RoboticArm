"""Explicit failed-box action; retains the motion owner through feeder clearance."""
from dataclasses import asdict
import hashlib
import json
import math
import time

from luggage_planning.joint_operation.safe_skip import SafeSkip,SkipRequest,SkipSafety,RemovalReceipt


def clear_pickup_scene(base, deadline, *, verify_return=False):
    from moveit_msgs.msg import PlanningScene,CollisionObject
    live=base.scene(deadline=deadline)
    if live.robot_state.attached_collision_objects:raise ValueError('SKIP_ATTACHED_SCENE_NOT_EMPTY')
    owned = [obj for obj in live.world.collision_objects if obj.id == base.pickup_id]
    if owned:
        if verify_return:
            from .scenes import same_payload_object
            if (len(owned) != 1 or len(base.last_owned_world) != 1
                    or not same_payload_object(owned[0], base.last_owned_world[0])):
                raise ValueError('RECOVERY_RETURNED_BOX_REPLACED')
        diff=PlanningScene(is_diff=True);diff.robot_state.is_diff=True
        diff.world.collision_objects=[CollisionObject(id=base.pickup_id,operation=CollisionObject.REMOVE)]
        from luggage_planning.motion.scene_write_scope import require_scene_scope
        require_scene_scope(diff,allowed_world={base.pickup_id},allowed_attached={base.pickup_id},allow_acm=True)
        result=base.rpc.call(base.apply_client,base.apply_type.Request(scene=diff),deadline,'skip_clear_pickup_scene')
        if result.success is not True:raise ValueError('SKIP_SCENE_CLEAR_REFUSED')
        if any(obj.id==base.pickup_id for obj in base.scene(deadline=deadline).world.collision_objects):
            raise ValueError('SKIP_SCENE_CLEAR_NOT_CONFIRMED')
    base.finalized=True;base.owned_payload=False


class SkipBoxExecution:
    def __init__(self,parent):
        from luggage_msgs.action import RecoverOrSkipBoxV1
        from luggage_msgs.srv import RemovePickupBoxV1
        from rclpy.action import ActionServer,GoalResponse,CancelResponse
        self.parent,self.node=parent,parent.node
        self.action,self.feeder_type=RecoverOrSkipBoxV1,RemovePickupBoxV1
        self.feeder=self.node.create_client(RemovePickupBoxV1,'/loading_cell/remove_pickup_box')
        self.owns_session=False;self.handle=None;self.recovery=None
        self.coordinator=SafeSkip(self)
        def accept(goal):
            valid=all((goal.request_id,goal.arrival_id,goal.pickup_task_id,goal.failed_request_id,
                       goal.feeder_box_id,goal.reason)) and math.isfinite(goal.budget_s) and 0<goal.budget_s<=parent.max_budget
            return (GoalResponse.ACCEPT if valid and not parent._active.locked()
                    and not parent.pickup_view.owns_session else GoalResponse.REJECT)
        def cancel(handle):
            if self.handle is handle:
                parent.owner.request_stop(handle);parent.motion.cancel()
            return CancelResponse.ACCEPT
        self.server=ActionServer(self.node,self.action,'/joint_operation/recover_or_skip_box',
            goal_callback=accept,cancel_callback=cancel,execute_callback=self.execute,callback_group=self.node._group)

    def cancelled(self):
        return self.handle.is_cancel_requested or self.parent.interlocked()

    def checkpoint(self,stage,*,feedback=True):
        goal=self.handle.request
        self.parent.journal.write(dict(kind='box_skip',stage=stage,arrival_id=goal.arrival_id,
            request_id=goal.request_id,failed_request_id=goal.failed_request_id,
            plan_digest=goal.failed_plan_digest,deadline_monotonic_s=self.deadline,
            may_have_payload=self.parent.machine.may_have_payload,
            motion_owned=self.parent.owner.motion_lock.locked(),owner_token=self.owner_token))
        if feedback:self.handle.publish_feedback(self.action.Feedback(arrival_id=goal.arrival_id,stage=stage))
        self.parent.record('skip_stage.json',json.dumps(dict(stage=stage,arrival_id=goal.arrival_id,
            owner_token=self.owner_token,deadline_monotonic_s=self.deadline,now_monotonic_s=time.monotonic())).encode())

    def fresh_vacuum(self,*,after=None):
        view=self.parent.pickup_view
        with view.vacuum_lock:sample=view.vacuum
        after=self.began if after is None else after
        if (sample is None or sample[0]<after or not 0<=time.monotonic()-sample[0]<=self.parent.motion.max_joint_age_ns/1e9):
            return None
        return sample[1:]

    def wait_vacuum(self,expected,*,after):
        while time.monotonic()<self.deadline and not self.cancelled():
            if self.fresh_vacuum(after=after)==expected:return
            time.sleep(.01)
        raise ValueError('SKIP_FRESH_VACUUM_CONFIRMATION_UNAVAILABLE')

    def stop_and_confirm(self,request):
        parent=self.parent
        self.checkpoint('SKIP_CONFIRM_CONTROLLER_AND_PAYLOAD')
        had_pending=parent.pending_motion_command is not None
        if parent.owner.motion_lock.locked():
            parent.owner.request_stop(self.failed_handle)
            parent.motion.cancel()
            while parent.owner.motion_lock.locked() and time.monotonic()<self.deadline and not self.cancelled():
                terminal=parent.motion.poll_terminal()
                if terminal is not None:
                    parent.record('skip_controller_terminal.json',json.dumps(asdict(terminal)).encode())
                    if parent.pending_motion_command is not None:
                        parent.machine.motion_finished(parent.pending_motion_command.token,success=False)
                        parent.pending_motion_command=None
                    if had_pending and not parent.ports.rpc.unresolved():parent._uncertain=False
                else:time.sleep(.01)
        if (parent.owner.motion_lock.locked() or parent.ports.rpc.unresolved()
                or parent._uncertain or parent._restored_unresolved):
            return SkipSafety(False,False,False,self.owner_token,'unresolved-owner')
        while self.fresh_vacuum() is None and time.monotonic()<self.deadline and not self.cancelled():time.sleep(.01)
        sample=self.fresh_vacuum()
        parent.record('skip_payload_state.json',json.dumps(dict(sample=sample,
            now_monotonic_s=time.monotonic(),action_began_monotonic_s=self.began)).encode())
        certain=sample in ((True,True),(False,False))
        if parent.machine.may_have_payload and sample!=(True,True):certain=False
        if not parent.machine.may_have_payload and sample!=(False,False):certain=False
        if parent.session.request_key is not self.handle:
            if not parent.owner.continue_recovery(parent.session,failed_request_key=self.failed_handle,
                                                  recovery_request_key=self.handle):
                return SkipSafety(False,False,False,self.owner_token,'ownership-continuation-refused')
        return SkipSafety(True,sample==(False,False),certain,self.owner_token,
                          hashlib.sha256(repr((sample,self.owner_token,time.monotonic_ns())).encode()).hexdigest())

    def recover(self,request,safety):
        if self.recovery is None:
            from luggage_planning.joint_operation.recovery_ports import HeldRecoveryPorts
            self.recovery=HeldRecoveryPorts(self)
        return self.recovery.recover(request,safety)

    def clear_pickup_scene(self):
        clear_pickup_scene(self.parent.ports, self.deadline)

    def remove_and_confirm(self,request,safety):
        self.wait_vacuum((False,False),after=time.monotonic())
        if self.parent.owner.motion_lock.locked():raise ValueError('SKIP_MOTION_NOT_TERMINAL')
        self.checkpoint('FEEDER_REMOVE_PENDING')
        response=self.parent.ports.rpc.call(self.feeder,self.feeder_type.Request(
            request_id=self.handle.request.request_id+':remove',arrival_id=request.arrival_id,
            expected_box_id=self.handle.request.feeder_box_id,owner_token=self.owner_token,
            budget_s=min(30.,max(0.,self.deadline-time.monotonic()))),self.deadline,'feeder_remove')
        if (response.arrival_id!=request.arrival_id or response.removed_box_id!=self.handle.request.feeder_box_id
                or not response.success or not response.pickup_clear_confirmed):
            return RemovalReceipt(False,response.receipt_id,response.arrival_id,False,response.reason)
        self.clear_pickup_scene()
        self.checkpoint('FEEDER_EMPTY_CONFIRMED')
        return RemovalReceipt(True,response.receipt_id,response.arrival_id,True,response.reason)

    def record(self,request,outcome):
        self.parent.record('skip_outcome.json',json.dumps(dict(request=asdict(request),outcome=asdict(outcome)),
                                                        sort_keys=True).encode())

    def execute(self,handle):
        from luggage_planning.joint_operation.search_keys import input_key
        parent=self.parent;goal=handle.request
        result=self.action.Result(disposition='FAULT')
        if not parent._active.acquire(blocking=False):
            result.reason='OPERATION_BUSY';handle.abort();return result
        binding=input_key('recover-or-skip-request-v1',goal)
        try:
            prior=parent.journal.skip_receipt(goal.request_id)
            if prior is not None:
                if prior['binding']!=binding:raise ValueError('SKIP_REQUEST_ID_REBOUND')
                if prior['result'].get('success') and (parent.session is not None or parent.journal.value['active'] is not None):
                    raise ValueError('SKIP_COMPLETION_OWNERSHIP_UNRESOLVED')
                for name,value in prior['result'].items():setattr(result,name,value)
                handle.succeed() if result.success else handle.abort()
                return result
            if getattr(parent, 'held_recovery', None) and parent.held_recovery.active:
                raise ValueError('HELD_RECOVERY_REQUIRES_RECONCILIATION')
            self.handle=handle;self.began=time.monotonic();self.failed_handle=parent.handle
            self.failed_plan=parent.machine.plan if goal.failed_plan_digest else None
            if goal.failed_plan_digest and (self.failed_plan is None or
                    self.failed_plan.plan_digest!=goal.failed_plan_digest or
                    self.failed_plan.identity.request_id!=goal.failed_request_id):
                raise ValueError('SKIP_ORIGINAL_FAILURE_BINDING_MISMATCH')
            result.physical_placed=bool(goal.physical_placed or (self.failed_plan is not None and
                parent.ports.released and not getattr(parent.ports,'recovery_release',False)))
            self.deadline=self.began+goal.budget_s
            if parent.interlocked():
                raise ValueError('CARRY_FAULT')
            if parent._restored_unresolved:raise ValueError('RESTORED_OWNERSHIP_REQUIRES_RECONCILIATION')
            if parent.session is not None:
                if (not goal.may_have_payload or self.failed_plan is None
                        or self.failed_plan.plan_digest!=goal.failed_plan_digest
                        or self.failed_plan.identity.request_id!=goal.failed_request_id
                        or not parent.machine.may_have_payload):
                    raise ValueError('RECOVERY_ORIGINAL_FAILURE_OWNERSHIP_MISMATCH')
                self.deadline=min(self.deadline,getattr(parent,'operation_deadline',0.))
            elif goal.may_have_payload:
                raise ValueError('HELD_RECOVERY_OWNERSHIP_MISSING')
            else:
                parent.session=parent.owner.begin('safe_box_skip',request_key=handle)
                if parent.session is None:raise ValueError('SHARED_MOTION_BUSY')
            self.owns_session=True
            self.owner_token=str(parent.session.sequence)+':'+goal.arrival_id+':'+goal.failed_plan_digest
            parent.handle=handle
            parent.directory=parent.evidence_root/(str(time.monotonic_ns())+'_skip_'+hashlib.sha256(goal.request_id.encode()).hexdigest()[:16])
            parent.directory.mkdir(exist_ok=False);parent.records=[];parent.bytes=0
            parent.record('recover_or_skip_goal',goal)
            parent.ports.deadline=self.deadline;parent.ports.cancelled=self.cancelled;parent.ports.rpc.cancelled=self.cancelled
            self.checkpoint('SKIP_ADMITTED')
            request=SkipRequest(goal.arrival_id,goal.pickup_task_id,goal.failed_request_id,goal.failed_plan_digest,
                                self.deadline,goal.reason,goal.may_have_payload,result.physical_placed)
            outcome=self.coordinator.run(request)
            result.disposition=outcome.disposition;result.reason=outcome.reason
            result.success=outcome.disposition=='SKIPPED'
            result.motion_terminal=not parent.owner.motion_lock.locked()
            result.empty_confirmed=bool(outcome.safety and outcome.safety.empty_confirmed)
            result.pickup_clear_confirmed=bool(outcome.removal and outcome.removal.pickup_clear_confirmed)
            result.recovery_receipt_id=outcome.recovery.receipt_id if outcome.recovery else ''
            result.removal_receipt_id=outcome.removal.receipt_id if outcome.removal else ''
            result.receipt_id=input_key('skip-terminal-v1',binding,asdict(outcome))
            parent.record('recover_or_skip_result',result)
            if result.success:self.checkpoint('SKIP_COMPLETE')
            parent.journal.remember_skip(goal.request_id,binding,{name:getattr(result,name)
                for name in result.get_fields_and_field_types()})
            if result.success:
                if self.failed_plan is not None:parent.journal.finish(self.failed_plan,self.node.get_clock().now().nanoseconds)
                else:parent.journal.write(None)
                if not parent.owner.finish(parent.session):raise ValueError('SKIP_OWNERSHIP_DISCHARGE_REFUSED')
                parent.session=None;parent._uncertain=False;self.owns_session=False
            else:
                parent._uncertain=True;self.checkpoint('SKIP_BLOCKED')
        except Exception as error:
            result.success=False;result.disposition='FAULT';result.reason=type(error).__name__+':'+str(error)
            if self.owns_session:
                parent._uncertain=True
                try:self.checkpoint('SKIP_EXCEPTION_BLOCKED')
                except Exception:pass  # Existing owner remains retained even if capture is exhausted.
        finally:
            parent._active.release()
        handle.succeed() if result.success else handle.abort()
        return result

    def poll_terminal(self):
        """Late controller terminal is evidence only, never automatic skip."""
        terminal=self.parent.motion.poll_terminal()
        if terminal is not None:
            self.parent.record('skip_late_terminal.json',json.dumps(asdict(terminal)).encode())
        # Recovery/removal/capture failure stays blocked with its retained owner.
