"""Rank one geometric batch, then spend bounded motion time in that order.

CandidateWorkflow remains the sole native pick/align/carry/place/certificate
implementation. This driver owns ordering only; SearchSchedule owns all credits
and the request deadline, and SearchSession owns shared validity and resources.
"""
from .trace_store import TraceStore, append_snapshot

from .tracked_memory import TrackedDict, TrackedList

from dataclasses import replace
from contextlib import nullcontext
import math

from luggage_planning.joint_operation.batch_schedule import BatchSearchSchedule
from luggage_planning.joint_operation.joint_candidate_work import CandidateCursor, CandidateWorkflow
from luggage_planning.joint_operation.joint_planner import kind_for, request_atlas
from luggage_planning.joint_operation.native_work import NativeWork, SearchPause
from luggage_planning.joint_operation.orientations import horizontal_orientation, search_orientation
from luggage_planning.joint_operation.planner import PreparationResult
from luggage_planning.joint_operation.position_batches import PositionBatchSource, placement_position_key
from luggage_planning.joint_operation.preparation_profile import StageTimings
from luggage_planning.joint_operation.search_session import SearchSession
from luggage_planning.joint_operation.search_types import CertifiedIncumbent, PlacementProposal, ResultState, WorkItem, WorkKind
from luggage_planning.joint_operation.search_keys import input_key
from luggage_planning.joint_operation.shared_planner import SharedOperationPlanner
from luggage_planning.joint_operation.shared_search_ports import SharedPhasePort, SharedConnectionPort, intern_candidate, shared_aperture_router
from luggage_planning.joint_operation.work_dispatch import WorkDispatcher
from luggage_planning.joint_operation.work_queue import QueuedWork
from luggage_planning.joint_operation.collection_diagnostics import CollectionDiagnostics


class BatchedSearchPlanner(SharedOperationPlanner):
    search_mode = 'batched'
    atlas_provider = None
    placement_policy = 'legacy'
    prune_certified_layout_ties = False

    def prepare(self, identity, start_joints, candidates, *, search_context, budget_s,
                absolute_deadline=None, cancelled=lambda:False, schedule=None,
                solution_score=None, adjacent_depth_regions=False, layout_area_tolerance_cells=0,
                candidate_deadline=None, **unused):
        began=self.clock()
        priority = self.placement_policy == 'priority'
        improvement_end = [math.inf]
        deferred = TrackedDict()
        blocked_allowances = []
        certified_positions = set()
        if (identity!=search_context.identity or tuple(start_joints)!=search_context.start_joints
                or not math.isfinite(budget_s) or budget_s<=0):
            raise ValueError('SEARCH_CONTEXT_OPERATION_MISMATCH')
        deadline=min(search_context.deadline,began+budget_s,
                     absolute_deadline if absolute_deadline is not None else math.inf)
        context=replace(search_context,deadline=deadline)
        trace=TraceStore()
        trace.extend([('search_mode','batched'), ('placement_policy', self.placement_policy)])
        trace.append(('layout_comparison_policy',dict(adjacent_depth_regions=adjacent_depth_regions,
            area_tolerance_cells=layout_area_tolerance_cells)))
        timing=StageTimings('batched_search',trace,clock=self.clock)
        if schedule is None:
            schedule=BatchSearchSchedule(began=began,planning_deadline=deadline-self.reserve_s,
                clock=self.clock,cancelled=cancelled,trace=trace)
            schedule.configure(slots=self.max_candidates,native=self.max_candidates,
                branches=self.max_branch_attempts,upper_present=False)
        schedule.certification_deadline=deadline
        session=SearchSession(context,content_reuse=self.content_reuse,identity_reuse=self.identity_reuse,max_bytes=self.session_max_bytes,clock=self.clock,
                              cancelled=cancelled,trace=trace)
        phases=SharedPhasePort(session,self.phase_port)
        connections=SharedConnectionPort(session,self.connections)
        router=shared_aperture_router(self.aperture_router,connections)
        dispatcher=WorkDispatcher(session)
        selected=[None]
        cursors=TrackedList()
        session.retained_state.update(cursors=cursors,budget_ledger=schedule.work_grants, deferred_positions=deferred)
        if isinstance(candidates,PositionBatchSource):
            source=candidates
        else:
            source=PositionBatchSource(((c,None) for c in candidates),
                key=lambda row:placement_position_key(context.snapshot.world_from_container.inverse().compose(row[0].world_from_settled_box)),
                score=lambda row:solution_score(row[0]) if solution_score else (),
                screen=lambda row:True,materialize=lambda row:row[0],clock=self.clock,
                deadline=schedule.deadline,cancelled=cancelled,trace=trace,schedule=schedule,
                allowed=lambda row:horizontal_orientation(context.snapshot.world_from_container.inverse().compose(
                    row[0].world_from_settled_box)) in context.allowed_orientation_ids,
                adjacent_regions=adjacent_depth_regions,area_tolerance_cells=layout_area_tolerance_cells,resumable=priority)
        if priority and not adjacent_depth_regions:
            source.incumbent_score = lambda: (session.incumbent.layout_score
                if session._live() and session.incumbent is not None else None)
        source.prune_certified_layout_ties = bool(self.prune_certified_layout_ties
            and priority and not adjacent_depth_regions)
        if hasattr(source, 'producer_state'):
            session.retained_state['producer_state'] = source.producer_state
        session.retained_state['positions']=source.positions
        session.retained_state['bindings']=source.bindings
        diagnostics=CollectionDiagnostics(identity.request_id)
        source.collection_diagnostics=diagnostics
        diagnostics.emit('search_begin',deadline_s=deadline,policy=self.placement_policy,
                         source_identity=str(context.snapshot.identity),start_joints=list(start_joints))

        def retain(plan,cursor,spans=()):
            if not session._live():return
            score=tuple(solution_score(cursor.candidate)) if solution_score else ()
            deps=tuple(sorted(cursor.dependencies))
            candidate_score = (*score,sum(leg.knots[-1].time_from_start_ns for leg in plan.legs),plan.candidate_id)
            diagnostics.emit('certificate_decision',candidate_id=plan.candidate_id,
                certificate_id=plan.certificate_id,plan_digest=plan.plan_digest,
                score=candidate_score,incumbent_score=session.incumbent.layout_score if session.incumbent else None,
                dependencies=deps,adopted_direct_dependencies=cursor.adopted_direct_dependencies,adopted=not(priority and session.incumbent is not None
                    and candidate_score>=session.incumbent.layout_score),
                leg_durations_ns=[leg.knots[-1].time_from_start_ns for leg in plan.legs])
            if priority and session.incumbent is not None and candidate_score >= session.incumbent.layout_score:
                return
            trace.append(('adopted_direct_dependencies', plan.certificate_id,
                          cursor.adopted_direct_dependencies))
            certified_positions.add(cursor.candidate.candidate_id)
            first = selected[0] is None
            session.retain_incumbent(CertifiedIncumbent(plan,(identity,plan.certificate_id),
                (*score,sum(leg.knots[-1].time_from_start_ns for leg in plan.legs),plan.candidate_id),
                (plan.certificate_id,),deps,cursor.adopted_direct_dependencies))
            if session.incumbent is not None:
                selected[0]=(plan,cursor.candidate,spans)
                trace.append(('incumbent',plan.candidate_id,score,self.clock()))
                if first and priority:
                    improvement_end[0] = min(schedule.deadline, self.clock()+max(0.,deadline-self.clock())/2)
                    schedule.improvement_deadline = improvement_end[0]
                    trace.append(('improvement_window',self.clock(),improvement_end[0]))
                if not priority:trace.append(('first_certificate_return',plan.candidate_id,self.clock()))
                diagnostics.frontier(source,deferred,session.incumbent,'adoption')

        atlas = request_atlas(self.atlas_provider,connections)
        if atlas is not None:atlas.resumable = priority
        workflow=CandidateWorkflow(self,session,schedule,phases,connections,router,
            atlas,timing,trace,retain)

        def advance(cursor,response=None):
            try:
                cursor.current=cursor.iterator.send(response)
            except StopIteration:
                cursor.finished,cursor.current=True,None
                cursor.iterator.close()
                session.release(cursor.candidate.candidate_id)
                diagnostics.emit('cursor_terminal',candidate_id=cursor.candidate.candidate_id,
                                 progress=cursor.progress,dependencies=sorted(cursor.dependencies))
            except (TypeError,ValueError,RuntimeError) as error:
                trace.append(('candidate_work_failed',cursor.candidate.candidate_id,type(error).__name__,str(error)))
                cursor.finished,cursor.current=True,None
                cursor.iterator.close()
                session.release(cursor.candidate.candidate_id)

        def has_local(position):
            return any(getattr(session.results[ref].payload,'phase',None) in ('PICK','PLACE')
                       and session.results[ref].state is ResultState.VALID
                       for cursor in position.cursors for ref in cursor.dependencies if ref in session.results)

        def new_cursor(position,row_index):
            candidate=timing.call('position_materialization',source.materialize,position.alternatives[row_index])
            if candidate is None:return None
            if not schedule.take('native'):return None
            candidate=timing.call('candidate_intern',intern_candidate,session,candidate)
            pose=context.snapshot.world_from_container.inverse().compose(candidate.world_from_settled_box)
            proposal=session.register_proposal(PlacementProposal(candidate.candidate_id,pose,
                search_orientation(pose, context.manual_side_pose),input_key('support-inputs',context.snapshot.identity,pose),
                {candidate.candidate_id}))
            group=tuple(schedule.candidate_groups.get(candidate.candidate_id,
                (False,0.,0,proposal.orientation_id.value)))
            schedule.native_regions.add(group[:3])
            cursor=CandidateCursor(candidate,group,row_index)
            cursor.iterator=workflow.work(cursor)
            position.append_cursor(cursor);cursors.append(cursor)
            timing.call('cursor_advance', advance, cursor)
            return cursor

        def run_position(position,pass_number):
            context = getattr(schedule, "for_position", None)
            with context(position) if context is not None else nullcontext():
                return run_position_work(position, pass_number)

        def release_position(position):
            deferred.pop(position.key, None)
            for cursor in position.cursors:
                if cursor.iterator is not None:
                    cursor.iterator.close()
                    cursor.iterator = None
                cursor.finished, cursor.current = True, None
                session.release(cursor.candidate.candidate_id)

        source.release_position = release_position

        def prune_position(position, stage):
            if not source.reject_certified_layout(position.score, None,
                    stage=stage, position_key=position.key):
                return False
            position.layout_tie_pruned = True
            release_position(position)
            source.pending.pop(position.key, None)
            return True

        def run_position_work(position,pass_number):
            attribute='first_spent_s' if pass_number==0 else 'retry_spent_s'
            allowance=(20. if pass_number==0 else 40.)-(0. if priority else getattr(position,attribute))
            deferred.pop(position.key, None)
            if allowance<=0:return
            entered=self.clock()
            dispatched=0
            end=min(entered+allowance,schedule.active_deadline,schedule.deadline,improvement_end[0])
            trace.append(('position_visit',position.key,pass_number,entered,end))
            try:
                while (self.clock()<end and session._live() and not session.resource_reason
                       and (priority or selected[0] is None)):
                    if prune_position(position, 'position_visit'):
                        break
                    cursor=next((c for c in position.cursors if not c.finished),None)
                    if cursor is None:
                        started_indices={c.order for c in position.cursors}
                        index=next((i for i in position.alternative_order if i not in started_indices),None)
                        if index is None and pass_number:
                            # A finished failed motion attempt may still own
                            # valid local witnesses. One explicit new allocation
                            # can explore it; global/per-binding credits remain.
                            previous=next((c for c in position.cursors
                                if c.order not in position.restarted_indices
                                and c.branch_attempts<self.candidate_branch_cap
                                and any(ref in session.results and
                                    getattr(session.results[ref].payload,'phase',None) in ('PICK','PLACE')
                                    and session.results[ref].state is ResultState.VALID
                                    for ref in c.dependencies)),None)
                            if previous is not None:
                                position.mark_restarted(previous.order)
                                cursor=CandidateCursor(previous.candidate,previous.group,previous.order,
                                    branch_attempts=previous.branch_attempts)
                                cursor.iterator=workflow.work(cursor)
                                position.append_cursor(cursor);cursors.append(cursor)
                                timing.call('cursor_advance', advance, cursor)
                                if cursor.finished:continue
                        if cursor is None and index is None:break
                        if cursor is None and schedule.used['native']>=schedule.limit('native'):break
                        if cursor is None:cursor=new_cursor(position,index)
                        if cursor is None:break
                        if prune_position(position, 'position_visit'):
                            break
                        if cursor.finished:continue
                    operation=cursor.current
                    if isinstance(operation,SearchPause):
                        break  # Same shared branch/layer cap; no hidden reset.
                    if operation is None:break
                    if pass_number and isinstance(getattr(operation.function,'__self__',None),
                                                   (SharedPhasePort,SharedConnectionPort)):
                        operation=replace(operation,kwargs=dict(operation.kwargs,allocation=pass_number))
                    witness,attempt=timing.call('work_key_compute',dispatcher.keys,operation)
                    def grant_and_bookkeep():
                        schedule.work_sequence+=1
                        item=WorkItem('work-'+str(schedule.work_sequence),kind_for(operation.stage),witness,attempt,
                            tuple(sorted(cursor.dependencies)),cursor.group,cursor.candidate.candidate_id,
                            (operation.stage,tuple(operation.kwargs.get('seed_indices',())),operation.budget_s),
                            enqueue_order=schedule.work_sequence)
                        queued=QueuedWork(item,operation,cursor,cursor.progress,cursor.order)
                        trace.append(('work_enqueued',item.item_id,item.kind.value,item.group,item.alternative_ref,
                                      item.dependency_refs,item.attempt_scope,witness,attempt))
                        if not timing.call('scheduler_enforce_limit',session.enforce_limit):return None
                        if not all(ref in session.results and session.results[ref].state is ResultState.VALID
                                   for ref in item.dependency_refs):
                            trace.append(('work_dependency_unavailable',item.item_id,item.dependency_refs))
                            return None
                        certificate=item.kind is WorkKind.CERTIFY
                        work_end = min(end,operation.kwargs['deadline'])
                        if priority and certificate:
                            work_end = min(deadline,end+self.reserve_s,improvement_end[0]+self.reserve_s)
                        grant=schedule.grant_work(item,operation.budget_s,certificate=certificate,
                                                  operation_deadline=work_end)
                        diagnostics.budget(schedule,end,operation.budget_s,grant is not None,
                                           item.item_id,operation.stage,self.clock())
                        if grant is None:
                            if not certificate and dispatcher.cached(queued) and self.clock()<end:
                                grant=end
                            else:
                                if (priority and operation.budget_s <= 40. and
                                        min(schedule.deadline, schedule.active_deadline, improvement_end[0], operation.kwargs['deadline'])-self.clock() >= operation.budget_s):
                                    deferred[position.key] = position
                                    trace.append(('position_work_deferred',position.key,operation.stage,
                                        dict(requested_s=operation.budget_s,granted_s=0.,remaining_s=max(0.,end-self.clock()),
                                             scope='unfinished_not_infeasible')))
                                if priority and position.key not in deferred:
                                    blocked_allowances.append(dict(position=position.key,stage=operation.stage,
                                        requested_s=operation.budget_s,granted_s=0.,
                                        remaining_request_s=max(0.,schedule.deadline-self.clock()),
                                        reason='VISIT_ALLOWANCE_LIMIT' if operation.budget_s>40. else 'INSUFFICIENT_REMAINING_ALLOWANCE'))
                                return None
                        trace.append(('work_dequeued',item.item_id,item.group,item.kind.value))
                        timing.unit=cursor.candidate.candidate_id
                        diagnostics.emit('work_dispatch',work_id=item.item_id,candidate_id=cursor.candidate.candidate_id,
                            stage=operation.stage,witness_key=witness,attempt_key=attempt,
                            dependencies=sorted(cursor.dependencies),allowed_deadline_s=grant)
                        return queued, grant, item
                    granted = timing.call('work_grant_and_bookkeeping', grant_and_bookkeep)
                    if granted is None:break
                    queued, grant, item = granted
                    result=timing.call(operation.stage,dispatcher.run,queued,grant)
                    diagnostics.emit('work_finish',work_id=item.item_id,result_ref=result.result_ref,
                                     valid=result.valid,actual_calls=result.actual_calls)
                    dispatched+=1
                    trace.append(('work_dispatched',item.item_id,result.result_ref,result.actual_calls,self.clock()))
                    if result.valid and result.result_ref:
                        cursor.dependencies.add(result.result_ref)
                        cursor.direct.record(result.value, result.result_ref, operation.stage)
                    if not session._live() or session.resource_reason:break
                    timing.call('cursor_advance', advance, cursor, result.value)
                    if prune_position(position, 'position_visit'):
                        break
                    if priority and cursor.candidate.candidate_id in certified_positions:break
            finally:
                if priority and not position.layout_tie_pruned:
                    for held in position.cursors:
                        op=held.current
                        if (not held.finished and isinstance(op,NativeWork)
                                and held.candidate.candidate_id not in certified_positions
                                and op.budget_s <= 40.
                                and min(schedule.deadline,schedule.active_deadline,improvement_end[0],op.kwargs['deadline'])-self.clock() >= op.budget_s):
                            deferred[position.key]=position
                if priority and pass_number and not dispatched and position.key in deferred:
                    deferred.pop(position.key)
                    blocked_allowances.append(dict(position=position.key,
                        reason='NO_PROGRESS_WITH_FULL_VISIT',granted_s=0.,
                        remaining_request_s=max(0.,schedule.deadline-self.clock())))
                elapsed=self.clock()-entered
                setattr(position,attribute,getattr(position,attribute)+elapsed)
                trace.append(('position_visit_finished',position.key,pass_number,elapsed,
                    'CERTIFIED' if any(c.candidate.candidate_id in certified_positions for c in position.cursors) else 'UNFINISHED',max(0.,self.clock()-end)))

        terminal='DECLARED_STREAMS_EXHAUSTED'
        try:
            while session._live() and not session.resource_reason and (not source.done or priority and deferred):
                if priority and self.clock() >= improvement_end[0]:
                    terminal='IMPROVEMENT_WINDOW_EXHAUSTED'
                    break
                if self.clock()>=schedule.deadline:break
                exhausted_reason = getattr(schedule, "dispatch_exhausted", lambda:None)()
                if exhausted_reason and not (priority and deferred):
                    terminal=exhausted_reason
                    break
                if priority and deferred:
                    batch=tuple(sorted(deferred.values(),key=lambda p:(p.score,p.order)))[:8]
                    resume=True
                else:
                    batch=source.next_batch()
                    resume=False
                diagnostics.emit('batch_selection',resume=resume,
                    selected=[p.key for p in batch],deferred_count=len(deferred),pending_count=len(source.pending))
                diagnostics.frontier(source,deferred,session.incumbent,'batch_selection')
                if source.exhausted and not batch:
                    terminal="NO_REMAINING_LAYER_ALLOWANCE"
                    break
                if not timing.call('scheduler_enforce_limit',session.enforce_limit):break
                for position in batch:
                    if prune_position(position, 'position_dispatch'):
                        continue
                    ready = getattr(schedule,'position_ready',None)
                    if ready is not None and not position.cursors and not ready(position):
                        # Earlier positions can spend several native grants.
                        # Preserve an untouched position when that consumes its
                        # layer allowance; resource deferral is not rejection.
                        source.pending[position.key] = position
                        trace.append(('position_deferred_for_layer_credit',position.key,position.layer))
                        continue
                    if priority and session.incumbent is not None and position.score > session.incumbent.layout_score[:len(position.score)]:
                        deferred.pop(position.key,None)
                        continue
                    run_position(position,1 if resume else 0)
                    if selected[0] is not None and not priority:break
                if selected[0] is not None and not priority:break
                for position in batch:
                    if has_local(position) and not priority:run_position(position,1)
                    if selected[0] is not None and not priority:break
                if selected[0] is not None and not priority:break
                if schedule.credit_reason():schedule.request_phase_yield(schedule.credit_reason())
            if selected[0] is not None and not priority:terminal='FIRST_CERTIFICATE'
            if priority:
                if cancelled():terminal='CANCELLED'
                elif self.clock() >= schedule.deadline:terminal='REQUEST_TIME_EXHAUSTED'
                if blocked_allowances and terminal=='DECLARED_STREAMS_EXHAUSTED':terminal='WORK_ALLOWANCE_UNAVAILABLE'
                append_snapshot(trace, ('priority_search_result',dict(blocked_allowances=blocked_allowances,incumbent=selected[0][0].candidate_id if selected[0] else None,
                    unfinished=[dict(key=p.key,score=p.score,
                        state='LAYOUT_TIE_PRUNED' if p.layout_tie_pruned else 'UNATTEMPTED' if not p.cursors else 'UNFINISHED',
                        better_than_incumbent=session.incumbent is None or p.score < session.incumbent.layout_score[:len(p.score)])
                        for p in source.positions.values() if not p.cursors or any(not c.finished for c in p.cursors)],
                    stop_reason=terminal,container_full=False)))
                remaining=max(0.,deadline-self.clock())
                append_snapshot(trace, ('priority_time_ledger',dict(elapsed_s=self.clock()-began,
                    available_work_s=max(0.,remaining-self.reserve_s),
                    certification_reserved_s=min(remaining,self.reserve_s),inflight_reserved_s=0.,
                    request_budget_s=deadline-began,overrun_s=max(0.,self.clock()-deadline))))
        except (TypeError,ValueError,RuntimeError) as error:
            terminal='SEARCH_EXPANSION_REFUSED'
            trace.append(('search_expansion_refused',type(error).__name__,str(error)))
        finally:
            diagnostics.frontier(source,deferred,session.incumbent,'search_exit')
            diagnostics.emit('search_exit',reason=terminal,cancelled=cancelled(),
                resource_reason=session.resource_reason,used=dict(schedule.used))
            diagnostics.close()
            for cursor in cursors:
                if cursor.iterator is not None:cursor.iterator.close()
            source.close()
        plan=candidate=None
        spans=()
        if session._live() and selected[0] is not None:plan,candidate,spans=selected[0]
        status='PLAN_READY' if plan is not None else 'CANCELLED' if cancelled() else 'SEARCH_INCOMPLETE'
        schedule.terminal_reason=session.invalid_reason or session.resource_reason or terminal
        trace.append(('search_finished',self.clock(),status,schedule.used['branches'],schedule.terminal_reason))
        trace.append(('search_session',session.record()))
        trace.append(('joint_schedule',schedule.record()))
        if not session._live():status,plan,candidate=('CANCELLED' if cancelled() else 'SEARCH_INCOMPLETE'),None,None
        session.finish()
        return PreparationResult(status,plan,tuple(trace),self.clock()-began,candidate,spans)
