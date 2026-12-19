"""Independent three-stage held return, never a six-leg loading plan."""
from dataclasses import dataclass,replace
import hashlib
import time

from luggage_planning.joint_operation.contracts import OperationIdentity,OPERATION_JOINTS
from luggage_planning.joint_operation.planner import timed_operation_leg,_connection_rows
from luggage_planning.joint_operation.recovery_geometry import recovery_candidate
from luggage_planning.placement_prior.contracts import Transform,finite_tuple


@dataclass(frozen=True)
class HeldReturnPlan:
    request_id: str
    failed_plan_digest: str
    identity: OperationIdentity
    original_snapshot: object
    geometry: object
    candidate: object
    target: object
    legs: tuple
    certificate_ids: tuple
    deadline: float
    route_digest: str

    def scene_for(self,index):
        return self.candidate.scenes.carry if index<2 else self.candidate.scenes.retreat


def return_digest(request_id,failed_plan_digest,identity,snapshot,geometry,candidate,target,legs,deadline):
    from luggage_planning.joint_operation.search_keys import input_key
    return input_key('held-return-v1',request_id,failed_plan_digest,identity,snapshot.identity,
        geometry.digest(),candidate.scenes.digests,target,legs,deadline)


def admit_return_plan(plan):
    if (type(plan) is not HeldReturnPlan or len(plan.legs)!=3
            or tuple(leg.name for leg in plan.legs)!=('return_carry','return_lower','return_retreat')
            or tuple(leg.phase for leg in plan.legs)!=('carry','carry','retreat')
            or len(plan.certificate_ids)!=3 or not all(plan.certificate_ids)
            or any(leg.joint_names!=OPERATION_JOINTS for leg in plan.legs)
            or any(left.knots[-1].positions!=right.knots[0].positions for left,right in zip(plan.legs,plan.legs[1:]))
            or plan.route_digest!=return_digest(plan.request_id,plan.failed_plan_digest,plan.identity,
                plan.original_snapshot,plan.geometry,plan.candidate,plan.target,plan.legs,plan.deadline)):
        raise ValueError('EXACT_CERTIFIED_HELD_RETURN_REQUIRED')
    return plan


class HeldReturnPlanner:
    def __init__(self,model,phases,connections,certifier,*,velocity_scale,acceleration_scale,clock=time.monotonic,hardware=False):
        self.model,self.phases,self.connections,self.certifier=model,phases,connections,certifier
        self.velocity_scale,self.acceleration_scale=velocity_scale,acceleration_scale
        self.hardware = hardware
        self.clock=clock

    def prepare(self,failed_plan,snapshot,geometry,start_joints,*,request_id,robot_state_stamp_ns,
                pickup_object_id,deadline,cancelled,source_current,record,vertical=None):
        if cancelled() or self.clock()>=deadline:raise ValueError('RECOVERY_ORIGINAL_DEADLINE_EXHAUSTED')
        start=finite_tuple(start_joints,6,'recovery current joints')
        current_tool=Transform.from_matrix(self.model.urdf.tcp(start,self.model.path))
        candidate,target=recovery_candidate(snapshot,geometry,current_tool,failed_plan.world_from_pick_box,
            pickup_object_id=pickup_object_id,request_id=request_id,vertical=vertical)
        identity=replace(failed_plan.identity,request_id=request_id,
            snapshot_id=hashlib.sha256(repr(snapshot.identity).encode()).hexdigest(),map_revision=snapshot.map_revision,
            robot_state_stamp_ns=robot_state_stamp_ns)
        if source_current(snapshot,geometry) is not True:raise ValueError('RECOVERY_CURRENT_SOURCE_REFUSED')
        local=self.phases.solve_phase(candidate,'PLACE',request_id=request_id,deadline=deadline,
            query_budget_s=min(self.phases.max_query_s,max(0.,deadline-self.clock())),cancelled=cancelled)
        record('recovery_local.json',dict(reason=local.reason,complete=local.complete,branches=len(local.branches)))
        for index,branch in enumerate(local.branches):
            if cancelled() or self.clock()>=deadline:break
            if not all((self.model.matches(branch.incoming[0],target.world_from_entry_tool),
                        self.model.matches(branch.incoming[-1],target.world_from_release_tool),
                        self.model.matches(branch.outgoing[-1],target.world_from_retreat_tool))):
                continue
            connection=self.connections.connect(candidate.scenes.carry,start,branch.incoming[0],
                request_id=request_id+':carry-'+str(index),deadline=deadline,cancelled=cancelled)
            rows=_connection_rows(connection,start,branch.incoming[0])
            if rows is None:continue
            legs = []
            for name, phase, path in (('return_carry', 'carry', rows),
                                      ('return_lower', 'carry', branch.incoming),
                                      ('return_retreat', 'retreat', branch.outgoing)):
                if cancelled() or self.clock() >= deadline:
                    raise ValueError('CANCELLED_OR_DEADLINE')
                legs.append(timed_operation_leg(name, phase, path, identity,
                                                self.velocity_scale, self.acceleration_scale,
                                                use_sim_time=not self.hardware))
                # NumPy spline extrema can monopolize the Python callback
                # threads. Yield between legs for the independent IO watchdog.
                if self.hardware:
                    time.sleep(.001)
            legs = tuple(legs)
            # Motion, release and independent current-state checks must fit the
            # single deadline supplied by the owning recovery action.
            duration=sum(leg.knots[-1].time_from_start_ns for leg in legs)/1e9
            if duration>=deadline-self.clock():continue
            digest=return_digest(request_id,failed_plan.plan_digest,identity,snapshot,geometry,candidate,target,legs,deadline)
            certificates=[]
            for leg_index,leg in enumerate(legs):
                scene=candidate.scenes.carry if leg_index<2 else candidate.scenes.retreat
                receipt=self.certifier.certify(scene,leg,digest,deadline=deadline,cancelled=cancelled)
                record('recovery_certificate.json',dict(index=leg_index,accepted=receipt.accepted,
                    reason=receipt.reason,certificate_id=receipt.certificate_id))
                if receipt.accepted is not True or not receipt.certificate_id:break
                certificates.append(receipt.certificate_id)
            if len(certificates)!=3 or cancelled() or self.clock()>=deadline:continue
            if source_current(snapshot,geometry) is not True:raise ValueError('RECOVERY_SOURCE_CHANGED')
            return admit_return_plan(HeldReturnPlan(request_id,failed_plan.plan_digest,identity,snapshot,
                geometry,candidate,target,legs,tuple(certificates),deadline,digest))
        raise ValueError('SAFE_RETURN_SEARCH_INCOMPLETE')
