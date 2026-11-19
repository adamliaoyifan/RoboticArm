"""Whole-operation preparation callback core; no execution or map-write effects."""
from dataclasses import dataclass
import hashlib
import json
import math
import time

from luggage_perception.ros_suction_domain import require_matching_detection
from luggage_planning.joint_operation.adapters import operation_plan_to_message
from luggage_planning.joint_operation.candidates import (
    CandidateBindingContext, group_placement_positions, propose_contacts,
)
from luggage_planning.joint_operation.placement_batches import placement_stream, interleave_candidate_streams
from luggage_planning.joint_operation.candidate_geometry import materialize_candidate
from luggage_planning.joint_operation.contact_search import ContactSearchCache
from luggage_planning.joint_operation.search_schedule import SearchSchedule, CandidateWorkGroup
from luggage_planning.joint_operation.search_accounting import SearchAccounting
from luggage_planning.joint_operation.placement_frontier import (
    FrontierCursor, rank_placements, is_floor_placement, FrontierRanking,
    pair_boundary_groups,
)
from luggage_planning.joint_operation.contracts import OperationIdentity, MAX_PLACEMENT_CANDIDATES, DIRECTED_CONTACT_REVERSALS
from luggage_perception.observed_suction_domain import ObservedSuctionDomain
from luggage_planning.placement_prior.contracts import PlacementCandidate, Snapshot, Transform
from luggage_planning.joint_operation.preparation_profile import PreparationBudget, StageTimings
from luggage_planning.joint_operation.preparation_refresh import FinalizedPreparation
from luggage_planning.joint_operation.search_evidence import PreparationSearchEvidence


@dataclass(frozen=True)
class PreparationInputs:
    # All inputs are admitted/pinned by the node's read-only snapshot adapter.
    snapshot: Snapshot
    domain: ObservedSuctionDomain
    placements: tuple
    world_from_reference_tool: Transform
    pickup_object_id: str
    retained_observation: object = None
    placement_admission: object = None

    def __post_init__(self):
        placements = tuple(self.placements)
        if (type(self.snapshot) is not Snapshot or type(self.domain) is not ObservedSuctionDomain
                or type(self.world_from_reference_tool) is not Transform
                or not isinstance(self.pickup_object_id,str) or not self.pickup_object_id.strip()
                or any(type(slot) is not PlacementCandidate for slot in placements)):
            raise ValueError('typed pinned operation inputs required')
        object.__setattr__(self,'placements',placements)


class JointOperationPreparation:
    def __init__(self, contacts, planner, contact_model, envelope_limits, *,
                 max_center_checks, max_contact_proposals_per_direction=2,
                 atlas=None, atlas_unavailable_reason='ATLAS_UNAVAILABLE_ONLINE_IK',
                 placement_batch_size=4,
                 budget=None, clock=time.monotonic):
        if type(max_center_checks) is not int or not 1 <= max_center_checks <= 4096:
            raise ValueError('bounded geometric centre checks required')
        if (type(max_contact_proposals_per_direction) is not int
                or not 1 <= max_contact_proposals_per_direction <= 4):
            raise ValueError('one to four directed contact proposals required')
        self.contacts,self.planner = contacts,planner
        self.model,self.limits = contact_model,envelope_limits
        self.max_center_checks,self.clock = max_center_checks,clock
        self.max_contact_proposals_per_direction = max_contact_proposals_per_direction
        if type(placement_batch_size) is not int or not 1 <= placement_batch_size <= MAX_PLACEMENT_CANDIDATES:
            raise ValueError('PLACEMENT_BATCH_SIZE_OUTSIDE_REQUEST_CAP')
        self.placement_batch_size = placement_batch_size
        self.atlas = atlas
        self.atlas_unavailable_reason = atlas_unavailable_reason
        self.budget = budget if budget is not None else PreparationBudget()
        if type(self.budget) is not PreparationBudget:
            raise ValueError('TYPED_PREPARATION_BUDGET_REQUIRED')

    def prepare(self, request, response, inputs, *, deadline, revalidate, finalize=None, cancelled=lambda:False):
        from luggage_msgs.msg import JointOperationPlanV2
        began = self.clock()
        response.success,response.reason = False,'SEARCH_INCOMPLETE'
        response.plan = JointOperationPlanV2()
        response.unresolved_contacts = []
        unresolved = []
        contact_cache = ContactSearchCache()
        schedule = None
        accounting = SearchAccounting()
        trace = [('atlas','QUALIFIED_PROPOSALS' if self.atlas else self.atlas_unavailable_reason)]
        search_evidence = PreparationSearchEvidence(inputs.domain)
        timing = StageTimings('candidate_preparation', trace, clock=self.clock)
        def stopped(): return cancelled() or self.clock() >= deadline
        def finish(reason):
            response.reason = reason
            response.unresolved_contacts = unresolved if reason == 'SEARCH_INCOMPLETE' else []
            trace.append(('preparation_search_evidence',search_evidence.record(reason)))
            trace.append(('contact_search_cache', contact_cache.stats()))
            trace.append(('candidate_accounting', accounting.record(
                adopted=response.plan.candidate_id if response.success else None)))
            if schedule is not None:
                trace.append(('search_completion', dict(phase=schedule.phase,
                    floor_search_incomplete=schedule.floor_search_incomplete)))
            response.trace_json = json.dumps(trace,separators=(',',':'),allow_nan=False)
            response.elapsed_s = max(0.,self.clock()-began)
            return response
        try:
            snapshot,domain = inputs.snapshot,inputs.domain
            if (not request.request_id or not request.observation_id or not request.robot_state_stamp_valid
                    or not 1 <= request.candidate_limit <= MAX_PLACEMENT_CANDIDATES or not math.isfinite(request.budget_s)
                    or not self.budget.admits(request.budget_s) or not math.isfinite(deadline)
                    or (request.geometry_hash,request.expected_map_revision,request.expected_model_sha256) !=
                       (snapshot.geometry_hash,snapshot.map_revision,snapshot.model_hash)):
                return finish('PREPARATION_INPUT_IDENTITY_MISMATCH')
            require_matching_detection(domain,request.detection,generation=int(request.generation),
                                       contact_model_hash=self.model.identity_hash)
            identity = OperationIdentity(request.request_id,snapshot.scene_revision,
                hashlib.sha256(repr(snapshot.identity).encode()).hexdigest(),snapshot.geometry_hash,
                snapshot.model_hash,snapshot.map_revision,request.observation_id,domain.stamp_ns,
                int(request.robot_state_stamp_ns),domain.box_id,domain.generation,domain.contact_model_hash)
            planning_deadline = deadline-self.planner.reserve_s
            timing.unit = request.request_id
            binding = timing.call('pickup_association', CandidateBindingContext,
                snapshot, domain, self.limits, inputs.pickup_object_id, request.observation_id)
            selected = None
            admitted_slots = set()
            schedule = SearchSchedule(began=began, planning_deadline=planning_deadline,
                clock=self.clock, cancelled=cancelled, trace=trace)
            placements = group_placement_positions(inputs.placements)
            ranking_surface = None
            frontier_ranking = None
            if inputs.placement_admission is not None:
                if inputs.placement_admission.surface is None:
                    from luggage_planning.placement_prior.requests import _placement_surface
                    inputs.placement_admission.surface = _placement_surface(
                        inputs.placement_admission.confirmed)[0]
                ranking_surface = inputs.placement_admission.surface
                frontier_ranking = FrontierRanking(domain.box_wdh, ranking_surface)
                placements = rank_placements(placements, domain.box_wdh, ranking_surface,
                    ranking=frontier_ranking)
            else:
                placements = placements[:request.candidate_limit]
            frontier_cache = {}
            def register(placement):
                region = (math.floor((frontier_ranking.hull.half_x-
                    placement.container_from_box.translation[0])/frontier_ranking.region_width+1e-9)
                    if frontier_ranking is not None else None)
                accounting.register(placement,floor=floor(placement),region=region)
            tried_bound = set()
            def floor(placement):
                return inputs.placement_admission is None or is_floor_placement(
                    placement, domain.box_wdh, ranking_surface)
            floor_slots = tuple(p for p in placements if floor(p))
            upper_slots = tuple(p for p in placements if not floor(p))
            for placement in placements:register(placement)
            def check_stop():
                return stopped() or schedule.stopped()
            def bind(contact, placement, rank):
                timing.unit = placement.slot_id
                return timing.call('candidate_geometry',binding.bind,
                    contact, placement, rank=rank)
            def target_groups(contact, placement, rank):
                """Replay cached pairs, then resume this geometry's exact suffix.

                128 remains the historical ranking window, not a search cutoff.
                Producer slices yield even when all checked targets are refused.
                Retained interior targets remain paired with boundaries; a standalone
                nominal fallback waits for the frontier suffix to be checked.
                """
                geometry = bind(contact, placement, rank).predicted_attachment
                is_floor = floor(placement)
                key = (geometry.digest(), is_floor)
                layer_slots = floor_slots if is_floor else upper_slots
                if key not in frontier_cache:
                    frontier_cache[key] = dict(cursor=FrontierCursor(layer_slots, geometry,
                        inputs.placement_admission, ranking=frontier_ranking), groups=[],
                        accepted=[], checked=0, paired_poses=set())
                state = frontier_cache[key]
                cursor, groups = state['cursor'], state['groups']
                index, nominal_pending = 0, True
                while True:
                    while index < len(groups):
                        yield groups[index]
                        index += 1
                    if nominal_pending and cursor.exhausted:
                        nominal_pending = False
                        yield (placement,)
                    if cursor.exhausted:return
                    if len(admitted_slots) >= request.candidate_limit:
                        if is_floor:schedule.floor_work_limited = True
                        return
                    if stopped() or self.clock() >= planning_deadline:return
                    batch = timing.call('placement_frontier',cursor.advance,
                        128-state['checked'],stop_requested=check_stop)
                    state['accepted'].extend(batch.new_placements)
                    state['checked'] += batch.proposed_count
                    trace.append(('placement_frontier_progress',geometry.digest(),is_floor,
                        dict(proposed=batch.proposed_count,rejected=batch.rejected_count,
                            raw_generated=batch.raw_generated_count,admission_checks=batch.admission_count,
                            pending=batch.pending_count,buffered=batch.buffered_count,
                            exhausted=batch.exhausted)))
                    if state['checked'] >= 128 or cursor.exhausted:
                        ordered = rank_placements(state['accepted'],domain.box_wdh,ranking_surface,
                            ranking=frontier_ranking)
                        new_groups = timing.call('frontier_continuations',pair_boundary_groups,
                            ordered,layer_slots,geometry,inputs.placement_admission,
                            ranking=frontier_ranking,stop_requested=stopped,seen_poses=state['paired_poses'])
                        for group in new_groups:
                            for target in group:register(target)
                        groups.extend(new_groups)
                        trace.append(('placement_frontier',geometry.digest(),is_floor,state['checked'],
                            state['checked']-len(state['accepted']),cursor.ranking.region_width,
                            not cursor.exhausted,[p.slot_id for p in ordered]))
                        state['accepted'],state['checked'] = [],0
                    # Shared pending window belongs to the cursor, not a consumer:
                    # another placement stream may resume it after this yield.
                    yield None

            def admitted_candidates(contact, targets, rank):
                nonlocal selected
                for target in targets:
                    if stopped() or self.clock() >= planning_deadline:return
                    is_floor = floor(target)
                    if (inputs.placement_admission is not None
                            and len(admitted_slots) >= request.candidate_limit
                            and target.slot_id not in admitted_slots):
                        if is_floor:schedule.floor_work_limited = True
                        return
                    candidate = bind(contact,target,rank)
                    bound_key = (candidate.predicted_attachment.digest(), contact.quality.evidence_sha256,
                                 target.container_from_box)
                    if inputs.placement_admission is not None and bound_key in tried_bound:
                        continue
                    tried_bound.add(bound_key)
                    if inputs.placement_admission is not None:
                        verdict = timing.call('bound_placement_admission',inputs.placement_admission,candidate)
                        trace.append(('bound_placement_admission',candidate.candidate_id,verdict))
                        accounting.branch(candidate,target,status=('admitted_not_materialized'
                            if verdict['accepted'] else 'admission_refused'),reason=verdict['reason'])
                        if not verdict['accepted']:
                            yield None
                            continue
                        admitted_slots.add(target.slot_id)
                    # Suspend this exact admitted branch across the layer handoff.
                    # Advancing to the next target here would lose it: its dedup
                    # key has already been consumed, but no native work ran.
                    while check_stop():
                        if stopped() or self.clock() >= planning_deadline:return
                        yield None
                    timing.unit = target.slot_id
                    candidate = timing.call('candidate_scenes',materialize_candidate,
                        snapshot,candidate,pickup_object_id=inputs.pickup_object_id)
                    if self.atlas is not None:
                        candidate,atlas_trace = timing.call('atlas_augmentation',self.atlas.augment,
                            candidate,request_id=request.request_id,
                            deadline=schedule.active_deadline,cancelled=cancelled,clock=self.clock)
                        trace.extend(atlas_trace)
                    selected = candidate
                    accounting.branch(candidate,target,status='native_candidate')
                    search_evidence.candidate_yielded()
                    trace.append(('candidate_scheduled',candidate.candidate_id,
                        'floor' if is_floor else 'upper',schedule.active_deadline))
                    yield candidate
            def candidates_for_placement(placement, groups):
                nonlocal selected
                if (inputs.placement_admission is not None and len(admitted_slots)>=request.candidate_limit
                        and placement.slot_id not in admitted_slots):
                    if floor(placement):schedule.floor_work_limited = True
                    return
                timing.unit = placement.slot_id
                accounting.attempt(placement)
                trace.append(('placement_attempt', groups, placement.slot_id,
                    placement.container_from_box.translation,
                    'FIRST_RANKED_PROPOSAL' if groups == 1 else 'PRIOR_PROPOSALS_NO_COMPLETE_PLAN'))
                target_box = snapshot.world_from_container.compose(placement.container_from_box)
                streams = []
                for contact_index,opposite in enumerate(DIRECTED_CONTACT_REVERSALS):
                    hint = inputs.world_from_reference_tool
                    if opposite:
                        hint = hint.compose(Transform((0.,0.,0.),(0.,0.,1.,0.)))
                    streams.append(propose_contacts(domain,self.model,
                        query_id=placement.slot_id+':heading-'+str(contact_index),
                        world_from_place_box=target_box,desired_world_from_tool=hint,
                        max_center_checks=self.max_center_checks,
                        max_proposals=self.max_contact_proposals_per_direction,
                        search_cache=contact_cache,stop_requested=check_stop))
                for contact_round in range(self.max_contact_proposals_per_direction):
                    timing.unit = placement.slot_id
                    if stopped() or self.clock() >= planning_deadline:return
                    proposed = []
                    awaiting = list(streams)
                    while awaiting:
                        stream = awaiting[0]
                        proposal = timing.call('contact_proposal',next,stream,None)
                        if proposal is None:
                            awaiting.pop(0)
                            continue
                        search_evidence.proposal(proposal)
                        trace.append((proposal.query_id,proposal.reason,proposal.checked_centres))
                        if proposal.reason == 'CONTACT_SEARCH_INTERRUPTED':
                            if floor(placement):schedule.floor_work_limited = True
                            # Keep this exact contact cursor and any earlier
                            # proposal in the round until this layer resumes.
                            yield None
                            if stopped() or self.clock() >= planning_deadline:return
                            continue
                        awaiting.pop(0)
                        if proposal.unresolved_probe is not None:
                            unresolved.append(proposal.unresolved_probe.to_message(placement,snapshot,
                                request.request_id,proposal.checked_centres))
                        if proposal.reason == 'OBSERVED_FOOTPRINT_PROPOSAL':proposed.append(proposal)
                    if not proposed:
                        yield None
                        break
                    trace.append(('contact_round',placement.slot_id,contact_round,
                        placement.container_from_box.translation))
                    evidence = timing.call('contact_quality',self.contacts.evaluate,domain,request.detection,
                        [p.to_message() for p in proposed],self.model,deadline=schedule.active_deadline,cancelled=cancelled,
                        retained_observation=inputs.retained_observation)
                    search_evidence.quality(evidence)
                    trace.append((placement.slot_id,evidence.reason,evidence.verdicts))
                    if not evidence.complete:
                        yield None
                        continue
                    if inputs.placement_admission is None:
                        for rank,contact in enumerate(evidence.contacts):
                            yield from admitted_candidates(contact,(placement,),rank)
                        continue
                    def pair_work(targets):
                        # Preserve a boundary/interior pair for each exact contact.
                        # The outer placement scheduler must not split this group
                        # after two yields and starve the second verified contact.
                        for rank,contact in enumerate(evidence.contacts):
                            yield from admitted_candidates(contact,targets,rank)
                    for rank,contact in enumerate(evidence.contacts):
                        for targets in target_groups(contact,placement,rank):
                            if stopped() or self.clock() >= planning_deadline:return
                            if targets is None:
                                yield None
                            else:
                                yield CandidateWorkGroup(pair_work(targets))
            def streams(rows):
                return [candidates_for_placement(placement,index+1)
                    for index,placement in enumerate(placement_stream(rows,
                        min(request.candidate_limit,self.placement_batch_size),trace))]
            def candidates():
                if inputs.placement_admission is None:
                    # Existing standalone fixture path has no layer contract.
                    yield from (candidate for candidate in interleave_candidate_streams(
                        streams(placements),len(DIRECTED_CONTACT_REVERSALS),trace)
                        if candidate is not None)
                else:
                    yield from schedule.candidates(streams(floor_slots),streams(upper_slots))
            if stopped(): return finish('CANCELLED_OR_DEADLINE')
            result = self.planner.prepare(identity,tuple(float(v) for v in request.start_joints),candidates(),
                budget_s=max(1e-9,deadline-self.clock()),absolute_deadline=deadline,cancelled=cancelled,
                candidate_deadline=lambda candidate:schedule.active_deadline)
            trace.extend(result.trace)
            if stopped(): return finish('CANCELLED_OR_DEADLINE')
            if result.status != 'PLAN_READY' or result.plan is None:
                return finish(result.status)
            final_plan = result.plan
            if finalize is not None:
                if selected is None or selected.candidate_id != final_plan.candidate_id:
                    return finish('PREPARATION_SELECTED_CANDIDATE_MISMATCH')
                final = timing.call('latest_map_finalization',finalize,final_plan,selected,inputs,deadline)
                if type(final) is not FinalizedPreparation:
                    return finish('PREPARATION_FINALIZATION_RESULT_INVALID')
                trace.extend(final.trace)
                if final.plan is None:return finish(final.reason)
                final_plan = final.plan
            elif not timing.call('snapshot_revalidation',revalidate,inputs,deadline):
                return finish('PREPARATION_SNAPSHOT_CHANGED')
            if stopped(): return finish('CANCELLED_OR_DEADLINE')
            output_identity = final_plan.identity if finalize is not None else identity
            message = operation_plan_to_message(final_plan,output_identity,final_plan.plan_digest)
            if stopped(): return finish('CANCELLED_OR_DEADLINE')
            response.plan,response.success = message,True
            return finish('PLAN_READY')
        except (TypeError,ValueError,RuntimeError) as error:
            trace.append(('input',type(error).__name__,str(error)))
            return finish('INVALID_PREPARATION_INPUT:'+str(error))
