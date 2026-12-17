"""Cross-candidate work scheduling under the existing SearchSchedule budget."""
from .trace_store import TraceStore

from .tracked_memory import TrackedDefaultDict, TrackedDeque, TrackedDict, TrackedList

from collections import defaultdict, deque
from dataclasses import fields, replace
import math

from luggage_planning.joint_operation.certified_layout import CertifiedLayoutSelection
from luggage_planning.joint_operation.connection import GeometricConnection
from luggage_planning.joint_operation.ik import SnapshotIKResult
from luggage_planning.joint_operation.joint_candidate_work import CandidateCursor, CandidateWorkflow
from luggage_planning.joint_operation.native_work import SearchPause
from luggage_planning.joint_operation.orientations import search_orientation
from luggage_planning.joint_operation.planner import JointOperationPlanner, PreparationResult
from luggage_planning.joint_operation.preparation_profile import StageTimings
from luggage_planning.joint_operation.search_keys import input_key
from luggage_planning.joint_operation.search_schedule import SearchSchedule
from luggage_planning.joint_operation.search_session import SearchSession
from luggage_planning.joint_operation.search_types import (
    BoundAlternative, CertifiedIncumbent, PlacementProposal, ResultState, WorkItem, WorkKind,
)
from luggage_planning.joint_operation.shared_planner import SharedOperationPlanner
from luggage_planning.joint_operation.shared_search_ports import (
    SharedPhasePort, SharedConnectionPort, intern_candidate, shared_aperture_router,
)
from luggage_planning.joint_operation.work_dispatch import WorkDispatcher
from luggage_planning.joint_operation.work_queue import QueuedWork, ReadyWorkQueue


def kind_for(stage):
    if stage.startswith('atlas_'): return WorkKind.ATLAS
    return dict(local_pick=WorkKind.LOCAL_PICK, local_place=WorkKind.LOCAL_PLACE,
        align=WorkKind.ALIGN, connection=WorkKind.CARRY, aperture_ik=WorkKind.IK,
        connection_check=WorkKind.PATH_CHECK, certification=WorkKind.CERTIFY)[stage]


def request_atlas(provider, connections):
    if provider is None: return None
    from luggage_planning.joint_operation.atlas import AtlasOperationHints
    return AtlasOperationHints(provider.reader, provider.ik, connections,
        scene_revision=provider.scene_revision, model_sha256=provider.model_sha256,
        operation_geometry_hash=provider.operation_geometry_hash,
        max_refinement_s=provider.max_refinement_s, fallback_time_fraction=provider.fallback_time_fraction,
        prefer_branch_quality=provider.prefer_branch_quality)


class JointSearchPlanner(SharedOperationPlanner):
    search_mode = 'joint'
    atlas_provider = None

    def prepare(self, identity, start_joints, candidates, *, search_context, budget_s,
                cancelled=lambda: False, absolute_deadline=None, candidate_deadline=None,
                schedule=None, solution_score=None, adjacent_depth_regions=False,
                layout_area_tolerance_cells=0, group_for=None):
        began = self.clock()
        if (identity != search_context.identity or tuple(start_joints) != search_context.start_joints
                or not math.isfinite(budget_s) or budget_s <= 0):
            raise ValueError('SEARCH_CONTEXT_OPERATION_MISMATCH')
        deadline = min(search_context.deadline, began+budget_s,
                       absolute_deadline if absolute_deadline is not None else math.inf)
        context = replace(search_context, deadline=deadline)
        trace = TraceStore()
        trace.append(('search_mode', 'joint'))
        timing = StageTimings('joint_search', trace, clock=self.clock)
        if schedule is None:
            schedule = SearchSchedule(began=began, planning_deadline=deadline-self.reserve_s,
                                      clock=self.clock, cancelled=cancelled, trace=trace)
            schedule.configure(slots=self.max_candidates, native=self.max_candidates,
                               branches=self.max_branch_attempts, upper_present=False)
        schedule.certification_deadline = deadline
        session = SearchSession(context,content_reuse=self.content_reuse, identity_reuse=self.identity_reuse, max_bytes=self.session_max_bytes, clock=self.clock,
                                cancelled=cancelled, trace=trace)
        phases = SharedPhasePort(session, self.phase_port)
        connections = SharedConnectionPort(session, self.connections)
        router = shared_aperture_router(self.aperture_router, connections)
        dispatcher, queue = WorkDispatcher(session), ReadyWorkQueue()
        cursors, pending, seen_bindings = TrackedList(), TrackedDefaultDict(TrackedDeque), set()
        selector = CertifiedLayoutSelection(area_tolerance_cells=layout_area_tolerance_cells) if adjacent_depth_regions else None
        certificates, alternatives = TrackedList(), TrackedDict()
        session.retained_state.update(cursors=cursors, pending=pending, work_rows=queue.rows,
            certificates=certificates, bound_alternatives=alternatives, layout_entries=selector.entries if selector else [],
            budget_ledger=schedule.work_grants)
        iterator, source_done, presented = iter(candidates), False, 0
        terminal = 'SEARCH_INCOMPLETE'

        def retain(plan, cursor, spans=()):
            score = timing.call('certified_layout_score', solution_score, cursor.candidate) if solution_score else ()
            if solution_score is not None:
                score = (*score, sum(leg.knots[-1].time_from_start_ns for leg in plan.legs), plan.candidate_id)
                trace.append(('certified_layout_score', plan.candidate_id, score))
            deps = tuple(sorted(cursor.dependencies))
            entry = (plan, cursor.candidate, deps, spans)
            certificates.append(entry)
            session.protected.update(deps)  # Layout bands may later select an earlier certified entry.
            if selector is not None:
                chosen_score, chosen = selector.retain(score, entry)
                trace.append(('certified_layout_selection', selector.last_decision))
            elif session.incumbent is None or score < session.incumbent.layout_score:
                chosen_score, chosen = score, entry
            else:
                chosen_score = session.incumbent.layout_score
                chosen = session.retained_state['incumbent_entry']
            selected_plan, selected_candidate, selected_deps, _ = chosen
            session.retained_state['incumbent_entry'] = chosen
            session.retain_incumbent(CertifiedIncumbent(selected_plan,
                (identity, selected_plan.certificate_id), chosen_score,
                (selected_plan.certificate_id,), selected_deps))
            trace.append(('incumbent', selected_candidate.candidate_id, chosen_score, self.clock()))
            schedule.begin_improvement()

        workflow = CandidateWorkflow(self, session, schedule, phases, connections, router,
            request_atlas(self.atlas_provider, connections), timing, trace, retain)

        def eligible(group):
            return not schedule.upper_present or bool(group[0]) == (schedule.phase == 'upper')

        def enqueue(cursor, operation):
            if isinstance(operation, SearchPause):
                cursor.current, cursor.deferred_phase = operation, schedule.phase
                trace.append(('work_paused', cursor.candidate.candidate_id, cursor.group, operation.reason, schedule.phase))
                return
            witness, attempt = dispatcher.keys(operation)
            schedule.work_sequence += 1
            item = WorkItem('work-'+str(schedule.work_sequence), kind_for(operation.stage), witness, attempt,
                tuple(sorted(cursor.dependencies)), cursor.group, cursor.candidate.candidate_id,
                (operation.stage, tuple(operation.kwargs.get('seed_indices', ())), operation.budget_s),
                enqueue_order=schedule.work_sequence)
            cursor.current = QueuedWork(item, operation, cursor, cursor.progress, cursor.order)
            cursor.deferred_phase = ''
            queue.push(cursor.current)
            trace.append(('work_enqueued', item.item_id, item.kind.value, item.group, item.alternative_ref,
                          item.dependency_refs, item.attempt_scope, item.witness_key, item.attempt_key))
            session.enforce_limit()

        def advance(cursor, response=None):
            timing.unit = cursor.candidate.candidate_id
            try:
                enqueue(cursor, cursor.iterator.send(response))
            except StopIteration:
                cursor.finished, cursor.current = True, None
                cursor.iterator.close()
                session.release(cursor.candidate.candidate_id)
            except (TypeError, ValueError, RuntimeError) as error:
                trace.append(('candidate_work_failed', cursor.candidate.candidate_id,
                              type(error).__name__, str(error)))
                cursor.finished, cursor.current = True, None
                cursor.iterator.close()
                session.release(cursor.candidate.candidate_id)

        def activate(group):
            if (not pending[group] or not eligible(group) or queue.rows.get(group)
                    or schedule.used['branches'] >= schedule.limits['branches']):
                return False
            if not schedule.take('native'):
                return False
            candidate, order = pending[group].popleft()
            schedule.native_regions.add(tuple(group[:3]))
            cursor = CandidateCursor(candidate, group, order)
            cursors.append(cursor)
            cursor.iterator = workflow.work(cursor)
            advance(cursor)
            return True

        def fill_one():
            nonlocal source_done, presented
            if source_done or presented >= self.max_candidates:
                source_done = True
                return False
            try:
                candidate = next(iterator)
            except StopIteration:
                source_done = True
                return False
            presented += 1
            if not JointOperationPlanner._candidate_matches(candidate, identity):
                trace.append((getattr(candidate, 'candidate_id', '<invalid>'), 'CANDIDATE_IDENTITY_MISMATCH'))
                return True
            candidate = intern_candidate(session, candidate)
            pose = context.snapshot.world_from_container.inverse().compose(candidate.world_from_settled_box)
            orientation = search_orientation(pose, context.manual_side_pose)
            if context.manual_side_pose is None and orientation not in context.allowed_orientation_ids:
                trace.append((candidate.candidate_id, 'ORIENTATION_NOT_ALLOWED', orientation.value))
                return True
            proposal = session.register_proposal(PlacementProposal(candidate.candidate_id, pose, orientation,
                input_key('support-inputs', context.snapshot.identity, pose), {candidate.candidate_id}))
            binding = input_key('bound-alternative', proposal.proposal_id, session.input_keys.compact(tuple(
                (field.name, getattr(candidate, field.name)) for field in fields(candidate) if field.name != 'candidate_id')))
            if binding in seen_bindings:
                trace.append(('bound_alternative_alias', candidate.candidate_id, proposal.proposal_id))
                return True
            seen_bindings.add(binding)
            from luggage_planning.joint_operation.candidate_geometry import BoundCandidateGeometry
            geometry = BoundCandidateGeometry(**{field.name:getattr(candidate,field.name)
                for field in fields(BoundCandidateGeometry)})
            alternatives[candidate.candidate_id] = BoundAlternative(candidate.candidate_id,
                proposal.proposal_id, input_key('grasp-binding',candidate.predicted_attachment,
                    candidate.world_from_pick_tool),geometry,
                phase_scenes_ref=input_key('phase-scenes',candidate.scenes.digests))
            group = tuple(group_for(candidate)) if group_for is not None else tuple(
                schedule.candidate_groups.get(candidate.candidate_id, (False, 0., 0, orientation.value)))
            pending[group].append((candidate, presented))
            activate(group)
            return True

        def resume_phase():
            for cursor in cursors:
                if (not cursor.finished and cursor.deferred_phase and cursor.deferred_phase != schedule.phase
                        and eligible(cursor.group)):
                    cursor.deferred_phase = ''
                    if isinstance(cursor.current, SearchPause): advance(cursor)
                    else: queue.push(cursor.current)
            for group in tuple(pending): activate(group)

        try:
            fill_one()
            while session._live() and not session.resource_reason:
                if session.incumbent is not None and (solution_score is None or schedule.improvement_done()) and not queue.has_certificate():
                    terminal = 'IMPROVEMENT_LIMIT' if solution_score is not None else 'PLAN_READY'
                    break
                resume_phase()
                chosen = queue.pop(eligible=eligible, ready=lambda row: all(
                    ref in session.results and session.results[ref].state is ResultState.VALID
                    for ref in row.item.dependency_refs))
                if chosen is None:
                    if not source_done:
                        if any(cursor.deferred_phase == schedule.phase for cursor in cursors) or schedule.credit_reason():
                            schedule.request_phase_yield('NO_READY_WORK')
                        if fill_one(): continue
                    # A standalone finite iterable has no regional generator to
                    # perform the layer handoff. Keep its already-known cursors.
                    if schedule.upper_present and schedule.phase == 'floor':
                        schedule.phase, schedule.active_deadline = 'upper', schedule.deadline
                        continue
                    if schedule.upper_present and schedule.phase == 'upper':
                        schedule.phase, schedule.active_deadline = 'floor_continuation', schedule.deadline
                        continue
                    terminal = 'DECLARED_WORK_INCOMPLETE' if any(not cursor.finished for cursor in cursors) else 'DECLARED_STREAMS_EXHAUSTED'
                    break
                operation, cursor = chosen.operation, chosen.owner
                certificate = chosen.item.kind is WorkKind.CERTIFY
                grant = schedule.grant_work(chosen.item, operation.budget_s, certificate=certificate,
                                           operation_deadline=operation.kwargs['deadline'])
                if grant is None and dispatcher.cached(chosen) and not certificate:
                    cache_deadline = min(schedule.deadline, schedule.active_deadline, schedule.improvement_deadline)
                    if self.clock() < cache_deadline:
                        grant = cache_deadline
                        trace.append(('work_cached_without_backend_allowance', chosen.item.item_id))
                if grant is None:
                    if operation.stage.startswith('atlas_'):
                        refusal = (SnapshotIKResult(False, False, 'INSUFFICIENT_FULL_ALLOWANCE')
                                   if operation.stage == 'atlas_ik' else
                                   GeometricConnection(False, False, 'INSUFFICIENT_FULL_ALLOWANCE'))
                        advance(cursor, refusal)
                    else:
                        cursor.deferred_phase = schedule.phase
                    continue
                trace.append(('work_dequeued', chosen.item.item_id, chosen.item.group, chosen.item.kind.value))
                timing.unit = cursor.candidate.candidate_id
                result = timing.call(operation.stage, dispatcher.run, chosen, grant)
                trace.append(('work_dispatched', chosen.item.item_id, result.result_ref, result.actual_calls, self.clock()))
                if result.valid and result.result_ref:
                    cursor.dependencies.add(result.result_ref)
                if not session._live() or session.resource_reason:
                    break
                advance(cursor, result.value)
                # One bounded proposal visit between native work items. A
                # route awaiting certification always gets that check first.
                if not queue.has_certificate(): fill_one()
        except (TypeError, ValueError, RuntimeError) as error:
            terminal = 'SEARCH_EXPANSION_REFUSED'
            trace.append(('search_expansion_refused',type(error).__name__,str(error)))
        finally:
            for cursor in cursors:
                if cursor.iterator is not None: cursor.iterator.close()
            close = getattr(iterator, 'close', None)
            if close is not None: close()
        plan = candidate = None
        spans = ()
        if session._live() and session.incumbent is not None:
            plan, candidate, _, spans = session.retained_state['incumbent_entry']
        status = 'PLAN_READY' if plan is not None else 'CANCELLED' if cancelled() else 'SEARCH_INCOMPLETE'
        schedule.terminal_reason = session.invalid_reason or session.resource_reason or terminal
        trace.append(('search_finished', self.clock(), status, schedule.used['branches'],
                      session.invalid_reason or session.resource_reason or terminal))
        trace.append(('search_session', session.record()))
        trace.append(('joint_schedule', schedule.record()))
        if not session._live():
            status, plan, candidate = ('CANCELLED' if cancelled() else 'SEARCH_INCOMPLETE'), None, None
        session.finish()
        return PreparationResult(status, plan, tuple(trace), self.clock()-began, candidate, spans)
