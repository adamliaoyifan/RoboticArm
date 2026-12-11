"""Whole-operation preparation callback core; no execution or map-write effects."""
from .frozen_scene import request_scenes
from .frontier_inputs import attachment_digest, request_frontier_inputs
from dataclasses import dataclass
from collections import deque
from functools import lru_cache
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
from luggage_planning.joint_operation.proposal_group_reuse import CompletedProposalGroups
from luggage_planning.joint_operation.placement_coverage import group_placements_by_region
from luggage_planning.joint_operation.orientations import horizontal_orientation
from luggage_planning.joint_operation.search_schedule import SearchSchedule, pose_key, diverse_members
from luggage_planning.joint_operation.search_accounting import SearchAccounting
from luggage_planning.joint_operation.placement_frontier import (
    FrontierCursor, rank_placements, is_floor_placement, FrontierRanking, compact_placements,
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
    boundary_voxels: object = None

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
                 budget=None, search_policy=None, clock=time.monotonic):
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
        from luggage_planning.joint_operation.preparation_search_policy import LegacyPreparationSearch
        self.search_policy = search_policy or LegacyPreparationSearch()
        self.atlas = atlas
        self.atlas_unavailable_reason = atlas_unavailable_reason
        self.budget = budget if budget is not None else PreparationBudget()
        if type(self.budget) is not PreparationBudget:
            raise ValueError('TYPED_PREPARATION_BUDGET_REQUIRED')

    @request_frontier_inputs
    @request_scenes
    def prepare(self, request, response, inputs, *, deadline, revalidate, finalize=None, cancelled=lambda:False, postprocess=None):
        from luggage_msgs.msg import JointOperationPlanV2
        began = self.clock()
        response.success,response.reason = False,'SEARCH_INCOMPLETE'
        response.plan = JointOperationPlanV2()
        response.unresolved_contacts = []
        unresolved = []
        contact_cache = ContactSearchCache()
        compact_groups_completed = CompletedProposalGroups()
        from .demand_groups import DemandGroups
        demand_groups = DemandGroups(self.search_policy.configuration.candidate_group_capacity) if self.search_policy.configuration.candidate_expansion == 'demand' else None
        binding = None
        schedule = None
        accounting = SearchAccounting()
        trace = [('atlas','QUALIFIED_PROPOSALS' if self.atlas else self.atlas_unavailable_reason)]
        from .contact_quality_reuse import ContactQualityReuse
        quality_port = (ContactQualityReuse(self.contacts, clock=self.clock, trace=trace,
            capacity=self.search_policy.configuration.contact_quality_cache_capacity)
            if self.search_policy.configuration.contact_quality_reuse else self.contacts)
        search_evidence = PreparationSearchEvidence(inputs.domain)
        timing = StageTimings('candidate_preparation', trace, clock=self.clock)
        def stopped(): return cancelled() or self.clock() >= deadline
        def finish(reason):
            response.reason = reason
            response.unresolved_contacts = unresolved if reason == 'SEARCH_INCOMPLETE' else []
            trace.append(('preparation_search_evidence',search_evidence.record(reason)))
            trace.append(('contact_search_cache', contact_cache.stats()))
            if quality_port is not self.contacts:
                trace.append(('contact_quality_reuse', quality_port.stats()))
            trace.append(('compact_group_reuse', compact_groups_completed.stats()))
            if demand_groups is not None:
                demand_groups.close()
                trace.append(('demand_groups', demand_groups.stats()))
            if binding is not None:
                trace.append(('contact_binding_cache', binding.contact_cache_stats()))
            trace.append(('candidate_accounting', accounting.record(
                adopted=response.plan.candidate_id if response.success else None)))
            if schedule is not None:
                trace.append(('search_completion', schedule.record()))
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
            make_prefilter = getattr(getattr(self.planner, 'endpoints', None), 'make_bound_prefilter', None)
            bound_prefilter = (timing.call('bound_prefilter_scene', make_prefilter,
                snapshot, inputs.pickup_object_id) if make_prefilter is not None else None)

            schedule = self.search_policy.make_schedule(began=began, planning_deadline=planning_deadline,
                clock=self.clock, cancelled=cancelled, trace=trace)
            placements = group_placement_positions(tuple(p for p in inputs.placements if self.search_policy.allows(p)))
            ranking_surface = None
            priority = self.search_policy.configuration.placement_policy == 'priority'
            frontier_ranking = None
            if inputs.placement_admission is not None:
                if inputs.placement_admission.surface is None:
                    from luggage_planning.placement_prior.requests import _placement_surface
                    inputs.placement_admission.surface = _placement_surface(
                        inputs.placement_admission.confirmed)[0]
                ranking_surface = inputs.placement_admission.surface
                router = getattr(self.planner, 'aperture_router', None)
                ranking_type = FrontierRanking
                if priority:
                    from .priority_placement import PriorityRanking
                    ranking_type = PriorityRanking
                frontier_ranking = ranking_type(domain.box_wdh, ranking_surface,
                    aperture=router.aperture if router is not None else None)
                if priority:
                    frontier_ranking.allowed_orientation_ids = tuple(v.value for v in self.search_policy.configuration.allowed_orientation_ids)
                placements = timing.call('frontier_ranking_sort', rank_placements, placements, domain.box_wdh, ranking_surface,
                    ranking=frontier_ranking)
            else:
                placements = placements[:request.candidate_limit]
            frontier_cache = {}
            coverage_cache = {}
            coverage_bounds = {}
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
            schedule.configure(slots=request.candidate_limit,
                native=getattr(self.planner, 'max_candidates', 16),
                branches=getattr(self.planner, 'max_branch_attempts', 8),
                upper_present=bool(upper_slots))
            def classify_region(placement):
                return (frontier_ranking.region_key(placement) if frontier_ranking is not None
                        else (False, 0, 0))
            def region(placement):
                return timing.call('region_classification', classify_region, placement)
            # Membership is fixed by the frozen preparation inputs. Reuse the
            # same stable groups for coverage, frontier and regional streams.
            floor_regions = timing.call('placement_region_index',
                group_placements_by_region, floor_slots, region)
            upper_regions = timing.call('placement_region_index',
                group_placements_by_region, upper_slots, region)
            schedule.regions.update(floor_regions)
            schedule.regions.update(upper_regions)
            for placement in placements:
                register(placement)
            def check_stop():
                return (stopped() or schedule.stopped()
                        or self.clock() >= schedule.production_deadline)
            def bind(prepared, placement):
                timing.unit = placement.slot_id
                return timing.call('candidate_geometry',prepared.bind, placement)
            @lru_cache(maxsize=4096)
            def pose_prefix(container_from_box):
                # Match scored_placement's world -> container round trip exactly.
                frame = snapshot.world_from_container
                pose = frame.inverse().compose(frame.compose(container_from_box))
                return frontier_ranking.priority_prefix(PlacementCandidate("nominal-prefix", pose))

            def nominal_prefix(target):
                # Request-scoped, bounded, exact pose reuse; IDs do not affect
                # these two preference fields. Never cache incumbent decisions.
                return pose_prefix(target.container_from_box)

            def reject_nominal(target, *, stage, required_prefixes=()):
                if not priority or frontier_ranking is None:
                    return False
                return self.search_policy.rejects_layout_prefix(source, nominal_prefix(target),
                    target.slot_id, stage=stage, required_prefixes=required_prefixes)

            def reject_frontier_group(rows, required_prefixes):
                if not priority or frontier_ranking is None:
                    return False
                # Exact minimum over all row members. Keep dependent retained
                # proposals unless their separately computed best prefix loses.
                prefix = min(nominal_prefix(target) for target in rows)
                group_id = 'frontier-row-'+hashlib.sha256(
                    repr(tuple(target.slot_id for target in rows)).encode()).hexdigest()
                return self.search_policy.rejects_layout_group(source, prefix, group_id,
                    group_size=len(rows), required_prefixes=required_prefixes)

            def frontier_groups(contact, placement, rank, prepared):
                geometry = bind(prepared, placement).predicted_attachment
                is_floor = floor(placement)
                region_key = region(placement)
                key = (attachment_digest(geometry), region_key)
                layer_slots = (floor_regions if is_floor else upper_regions).get(region_key, ())
                if key not in frontier_cache:
                    # A boundary can seed a better retained continuation. Do not
                    # remove it unless the entire source pool's best prefix loses.
                    required_prefixes = ((min(nominal_prefix(p) for p in layer_slots),)
                        if priority and frontier_ranking is not None and layer_slots else ())
                    frontier_cache[key] = dict(cursor=FrontierCursor(layer_slots, geometry,
                        inputs.placement_admission, ranking=frontier_ranking, region=region_key[2],
                        reject_candidate=lambda target:reject_nominal(target, stage='frontier_pre_admission',
                            required_prefixes=required_prefixes),
                        reject_group=lambda rows:reject_frontier_group(rows, required_prefixes)), groups=[],
                        accepted=[], checked=0, paired_poses=set())
                state = frontier_cache[key]
                cursor, groups = state['cursor'], state['groups']
                index = 0
                while True:
                    while index < len(groups):
                        yield groups[index]
                        index += 1
                    if cursor.exhausted:return
                    if stopped() or self.clock() >= planning_deadline:return
                    batch = timing.call('placement_frontier',cursor.advance,
                        128-state['checked'],stop_requested=check_stop)
                    state['accepted'].extend(batch.new_placements)
                    state['checked'] += batch.proposed_count
                    trace.append(('placement_frontier_progress',attachment_digest(geometry),is_floor,
                        dict(proposed=batch.proposed_count,rejected=batch.rejected_count,
                            raw_generated=batch.raw_generated_count,admission_checks=batch.admission_count,
                            pending=batch.pending_count,buffered=batch.buffered_count,
                            preference_pruned=batch.pruned_in_visit,
                            group_pruned=batch.group_pruned_in_visit,
                            total_preference_pruned=batch.preference_pruned_count,
                            exhausted=batch.exhausted)))
                    if state['checked'] >= 128 or cursor.exhausted:
                        ordered = timing.call('frontier_ranking_sort', rank_placements, state['accepted'],domain.box_wdh,ranking_surface,
                            ranking=frontier_ranking)
                        new_groups = timing.call('frontier_continuations',pair_boundary_groups,
                            ordered,layer_slots,geometry,inputs.placement_admission,
                            ranking=frontier_ranking,stop_requested=stopped,seen_poses=state['paired_poses'],
                            reject_candidate=lambda target:reject_nominal(target, stage='continuation_pre_admission'))
                        for group in new_groups:
                            for target in group:register(target)
                        groups.extend(new_groups)
                        trace.append(('placement_frontier',attachment_digest(geometry),is_floor,state['checked'],
                            state['checked']-len(state['accepted']),cursor.ranking.region_width,
                            not cursor.exhausted,[p.slot_id for p in ordered]))
                        state['accepted'],state['checked'] = [],0
                    # Shared pending window belongs to the cursor, not a consumer:
                    # another placement stream may resume it after this yield.
                    yield None

            def target_groups(contact, placement, rank, prepared):
                """Keep the first choice, then explore frontier and interior together.

                A contact is measured at pickup. Rebinding it to another target
                already underlies frontier generation; every interior binding
                passes exactly the same admission and native checks.
                """
                from .placement_coverage import progressive_placements
                from .search_schedule import interleave_work
                yield (placement,)
                key = region(placement)
                if key not in coverage_cache:
                    rows = (floor_regions if floor(placement) else upper_regions).get(key, ())
                    coverage_cache[key] = timing.call('placement_coverage',
                        lambda:tuple(progressive_placements(rows)))
                    if priority and frontier_ranking is not None:
                        from .layout_bounds import FiniteLayoutBound
                        coverage_bounds[key] = timing.call('retained_group_bound',
                            FiniteLayoutBound.from_placements, coverage_cache[key],
                            nominal_prefix, namespace='retained-group')
                def retained():
                    # Every member is known and frozen. Recheck the live
                    # incumbent; no cached rejection or geometric claim.
                    bound = coverage_bounds.get(key)
                    if bound is not None and self.search_policy.rejects_layout_group(
                            source, bound.prefix, bound.group_id, group_size=bound.count,
                            required_prefixes=(), stage='retained_group_pre_binding'):
                        return
                    yield from ((p,) for p in coverage_cache[key])
                geometry = bind(prepared, placement).predicted_attachment
                def compact_groups_with_stop(producer_stop):
                    # Exact producer inputs plus the existing downstream
                    # binding duplicate identity. Query IDs do not participate
                    # in tried_bound; a changed contact witness still must run.
                    pose = placement.container_from_box
                    group_key = (attachment_digest(geometry), contact.quality.evidence_sha256,
                        pose.translation[2], pose.quaternion_xyzw,
                        frontier_ranking.region_key(placement))
                    proposals = iter(compact_groups_completed.rows(group_key,
                        lambda stop:self.search_policy.compact_placements(placement, geometry,
                            inputs.placement_admission, frontier_ranking, stop_requested=stop),
                        producer_stop))
                    sentinel = object()
                    try:
                        while True:
                            first = timing.call('compact_placements', next, proposals, sentinel)
                            if first is sentinel:
                                break
                            second = timing.call('compact_placements', next, proposals, None)
                            yield (first,) if second is None else (first, second)
                    finally:
                        proposals.close()
                if demand_groups is None:
                    yield from interleave_work((compact_groups_with_stop(check_stop), retained(),
                                                 frontier_groups(contact, placement, rank, prepared)))
                else:
                    # Compact producers depend on z/quaternion/region, while
                    # retained/frontier producers use the complete region pool.
                    # Include the exact downstream binding duplicate identity.
                    shared = (attachment_digest(geometry), contact.quality.evidence_sha256, key)
                    pose = placement.container_from_box
                    compact_key = ('compact', shared, pose.translation[2], pose.quaternion_xyzw)
                    yield from interleave_work((
                        demand_groups.rows(('retained', shared), lambda stop:retained(), check_stop),
                        demand_groups.rows(compact_key, lambda stop:
                            compact_groups_with_stop(stop), check_stop),
                        demand_groups.rows(('frontier', shared), lambda stop:
                            frontier_groups(contact, placement, rank, prepared), check_stop)))

            def admitted_candidates(contact, targets, rank, prepared):
                nonlocal selected
                admitted = []
                for target in targets:
                    register(target)
                    if stopped() or self.clock() >= planning_deadline:return
                    # Validate/reuse the frozen contact part before allocating
                    # any target transforms. This is exactly the old bound key.
                    bound_key = prepared.duplicate_key(target)
                    if inputs.placement_admission is not None and bound_key in tried_bound:
                        yield None
                        continue
                    tried_bound.add(bound_key)
                    # The nominal prefix needs no grasp or attachment. Avoid
                    # constructing a binding already proven unable to improve.
                    # Unsupported orientations retain their existing rejection path.
                    if self.search_policy.allows(target) and reject_nominal(
                            target, stage="pre_binding"):
                        yield None
                        continue
                    candidate = bind(prepared,target)
                    # The lazy producer runs only after source construction and
                    # planner-owned incumbent wiring. Apply the identical bound
                    # before geometric admission and its replay evidence cost.
                    if self.search_policy.rejects_layout_before_admission(source, (candidate, target)):
                        yield None
                        continue
                    # Only a fully bound target has the exact attachment-aware
                    # eight-dimensional score. A nominal proposal can generate
                    # better compact/frontier children, so never prune its
                    # producer or contact stream using this target's score.
                    if (priority and frontier_ranking is not None
                            and getattr(source, 'prune_certified_layout_ties', False)
                            and not source.adjacent_regions
                            and source.incumbent_score() is not None
                            and self.search_policy.allows(target)
                            and source.reject_certified_layout(
                                solution_score(candidate, stage='pre_admission'),
                                candidate.candidate_id, stage='pre_admission')):
                        yield None
                        continue
                    if inputs.placement_admission is not None:
                        verdict = timing.call('bound_placement_admission',inputs.placement_admission,candidate)
                        trace.append(('bound_placement_admission',candidate.candidate_id,verdict))
                        accounting.branch(candidate,target,status=('admitted_not_materialized'
                            if verdict['accepted'] else 'admission_refused'),reason=verdict['reason'])
                        if not verdict['accepted']:
                            yield None
                            continue
                    hint_key = ()
                    lookup = getattr(self.atlas, 'rank_bound', None)
                    if lookup is not None:
                        hint_key, hint = timing.call('atlas_rank_hint', lookup, candidate, snapshot)
                        trace.append(('atlas_rank_hint', candidate.candidate_id, hint))
                    admitted.append((hint_key, len(admitted), candidate, target))
                # Hint ordering is bounded by this target group, never a gate.
                for _, _, candidate, target in sorted(admitted, key=lambda row: row[:2]):
                    while check_stop():
                        if stopped() or self.clock() >= planning_deadline:return
                        yield None
                    if frontier_ranking is not None:
                        gap = frontier_ranking.side_gap(target)
                        trace.append(('placement_layout', candidate.candidate_id, dict(
                            source=('compact' if target.slot_id.startswith('compact-') else
                                    'frontier' if target.slot_id.startswith('frontier-') else 'retained'),
                            gap_m=gap.distance_m, overlap_m=gap.overlap_m,
                            gap_source=gap.source)))
                    yield candidate, target

            def candidates_for_placement(placement, groups):
                nonlocal selected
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
                    evidence = timing.call('contact_quality',quality_port.evaluate,domain,request.detection,
                        [p.to_message() for p in proposed],self.model,
                        deadline=min(schedule.active_deadline,schedule.production_deadline),cancelled=cancelled,
                        retained_observation=inputs.retained_observation)
                    search_evidence.quality(evidence)
                    trace.append((placement.slot_id,evidence.reason,evidence.verdicts))
                    if not evidence.complete:
                        yield None
                        continue
                    if inputs.placement_admission is None:
                        for rank,contact in enumerate(evidence.contacts):
                            prepared = timing.call('contact_binding', binding.for_contact, contact, rank=rank)
                            yield from admitted_candidates(contact,(placement,),rank,prepared)
                        continue
                    # Contact and target associations never make atomic work groups.
                    def contact_work(contact, rank):
                        if stopped() or self.clock() >= planning_deadline:return
                        prepared = timing.call('contact_binding', binding.for_contact, contact, rank=rank)
                        for targets in target_groups(contact, placement, rank, prepared):
                            if stopped() or self.clock() >= planning_deadline:return
                            if targets is None:
                                yield None
                            else:
                                yield from admitted_candidates(contact, targets, rank, prepared)
                    from luggage_planning.joint_operation.search_schedule import interleave_work
                    yield from interleave_work(contact_work(contact, rank)
                        for rank, contact in enumerate(evidence.contacts))
            def streams(buckets):
                # At most two active placement producers per region. Reuse the
                # frozen membership index without classifying the layer again.
                def regional_work(members):
                    def category(placement):
                        pose = placement.container_from_box
                        transverse = min(2, max(0, int(3 * (pose.translation[1] +
                            frontier_ranking.hull.half_y) / (2 * frontier_ranking.hull.half_y))))
                        return pose_key(pose)[3:], transverse
                    remaining = iter(members if demand_groups is not None else diverse_members(members, category))
                    pending = deque()
                    exhausted = False
                    try:
                        while pending or not exhausted:
                            if len(pending) < 2 and not exhausted:
                                placement = next(remaining, None)
                                if placement is None:
                                    exhausted = True
                                else:
                                    pending.append(candidates_for_placement(placement, 1))
                            if not pending:continue
                            stream = pending.popleft()
                            try:
                                value = next(stream)
                            except StopIteration:
                                continue
                            pending.append(stream)
                            yield value
                    finally:
                        for stream in pending:stream.close()
                return [regional_work(buckets[key]) for key in sorted(buckets)]
            def raw_candidates():
                if inputs.placement_admission is None:
                    return interleave_candidate_streams(
                        (candidates_for_placement(p, i+1) for i, p in enumerate(placement_stream(
                            placements, min(request.candidate_limit, self.placement_batch_size), trace))),
                        len(DIRECTED_CONTACT_REVERSALS), trace)
                return schedule.candidates(streams(floor_regions), streams(upper_regions))

            def screen_position(row):
                bound, target = row
                timing.unit = target.slot_id
                if bound_prefilter is not None:
                    screened = timing.call('bound_target_prefilter', bound_prefilter, bound)
                    if screened.rejected:
                        accounting.branch(bound, target, status='geometry_prefilter_rejected', reason=screened.reason)
                        trace.append(('candidate_prefilter_rejected', bound.candidate_id, screened.record()))
                        return False
                return True

            def materialize_position(row):
                nonlocal selected
                bound, target = row
                timing.unit = target.slot_id
                candidate = timing.call('candidate_scenes', materialize_candidate,
                    snapshot, bound, pickup_object_id=inputs.pickup_object_id)
                prefilter = getattr(getattr(self.planner, 'endpoints', None), 'prefilter', None)
                if prefilter is not None and bound_prefilter is None:
                    screened = timing.call('candidate_prefilter', prefilter, candidate,
                        request_id=request.request_id,
                        deadline=self.search_policy.candidate_deadline(schedule, planning_deadline),
                        cancelled=cancelled)
                    if screened.rejected:
                        accounting.branch(candidate, target, status='geometry_prefilter_rejected',
                                          reason=screened.reason)
                        trace.append(('candidate_prefilter_rejected', candidate.candidate_id, screened.record()))
                        return None
                if stopped():return
                if self.clock() >= self.search_policy.candidate_deadline(schedule, planning_deadline):
                    # Scene construction/prefiltering can finish after
                    # this region's slice. Let the scheduler advance;
                    # no native opportunity or Atlas work occurred.
                    accounting.branch(candidate, target, status='time_deferred',
                                      reason='CANDIDATE_SLICE_EXPIRED')
                    trace.append(('candidate_prefilter_deferred', candidate.candidate_id,
                                  'CANDIDATE_SLICE_EXPIRED'))
                    return None
                # A proven geometric rejection spent no native search
                # opportunity. Charge position/native quotas only once
                # this candidate can actually reach the native planner.
                if inputs.placement_admission is not None and not schedule.admit_pose(target.container_from_box,
                        layer="floor" if floor(target) else "upper"):
                    schedule.floor_work_limited |= floor(target)
                    schedule.terminal_reason = 'SLOTS_CAP'
                    return
                if inputs.placement_admission is not None and not self.search_policy.charge_native(schedule):
                    schedule.terminal_reason = 'NATIVE_CAP'
                    return
                if self.atlas is not None:
                    candidate, atlas_trace = timing.call('atlas_augmentation', self.search_policy.augment,
                        self.atlas, candidate, request_id=request.request_id,
                        deadline=self.search_policy.candidate_deadline(schedule, planning_deadline),
                        cancelled=cancelled, clock=self.clock)
                    trace.extend(atlas_trace)
                selected = candidate
                accounting.branch(candidate, target, status='native_candidate')
                self.search_policy.native_opportunity(schedule, region(target))
                from luggage_planning.joint_operation.orientations import horizontal_orientation
                schedule.candidate_groups[candidate.candidate_id] = (*region(target), horizontal_orientation(target.container_from_box).value)
                search_evidence.candidate_yielded()
                trace.append(('candidate_scheduled', candidate.candidate_id,
                    'floor' if floor(target) else 'upper',
                    min(schedule.current_candidate_deadline, schedule.improvement_deadline)))
                trace.append(('candidate_region', candidate.candidate_id, region(target),
                              pose_key(target.container_from_box)))
                return candidate
            def scored_placement(candidate):
                # Both optimistic prefix and final score consume this exact
                # reconstruction, including floating-point cell boundaries.
                pose = snapshot.world_from_container.inverse().compose(candidate.world_from_settled_box)
                return PlacementCandidate(candidate.candidate_id, pose)

            def solution_score(candidate, *, stage="certified"):
                placement = scored_placement(candidate)
                pose = placement.container_from_box
                if priority:
                    score, detail = frontier_ranking.evaluate(
                        placement, candidate.predicted_attachment,
                        inputs.placement_admission)
                    trace.append(('placement_policy_score', stage, candidate.candidate_id, detail))
                    return score
                score = frontier_ranking.solution_key(PlacementCandidate(candidate.candidate_id, pose))
                if inputs.boundary_voxels is None:
                    return (*score[:3], 0, *score[3:])
                from luggage_packing.attachment_geometry_adapter import placement_geometry
                geometry = placement_geometry(candidate.predicted_attachment)
                centre, axes = geometry.at_release(pose.translation, pose.quaternion_xyzw,
                    inputs.placement_admission.release_gap_m)
                overlap = inputs.boundary_voxels.overlap_count(centre,
                    geometry.conservative_dimensions_wdh, axes, inputs.placement_admission.margin)
                trace.append((stage+'_hull_boundary_voxels', candidate.candidate_id, overlap))
                return (*score[:3], overlap, *score[3:])
            if stopped(): return finish('CANCELLED_OR_DEADLINE')
            from luggage_planning.joint_operation.search_keys import input_key
            from luggage_planning.joint_operation.position_batches import placement_position_key
            support_context_key = input_key("batch-support-context", snapshot.identity)
            source = self.search_policy.candidate_source(raw_candidates(),
                key=lambda row:placement_position_key(row[1].container_from_box, support_context_key),
                score=lambda row:solution_score(row[0], stage='proposal') if frontier_ranking is not None else (),
                optimistic_score=(lambda row:frontier_ranking.priority_prefix(scored_placement(row[0])))
                    if priority and frontier_ranking is not None else None,
                screen=screen_position, materialize=materialize_position, clock=self.clock,
                deadline=planning_deadline, cancelled=cancelled, trace=trace, schedule=schedule,
                allowed=lambda row:self.search_policy.allows(row[1]),
                layer=lambda row:"floor" if floor(row[1]) else "upper",
                adjacent_regions=frontier_ranking is not None and not priority,
                area_tolerance_cells=frontier_ranking.layout_area_tolerance_cells if frontier_ranking is not None else 0)
            producer_state = {}
            if demand_groups is not None: producer_state['demand_groups'] = demand_groups.entries
            if quality_port is not self.contacts: producer_state['quality'] = quality_port.entries
            if producer_state: source.producer_state = producer_state
            result = self.planner.prepare(identity,tuple(float(v) for v in request.start_joints),source,
                budget_s=max(1e-9,deadline-self.clock()),absolute_deadline=deadline,cancelled=cancelled,
                candidate_deadline=lambda candidate:self.search_policy.candidate_deadline(schedule, planning_deadline),
                **self.search_policy.planner_inputs(identity, snapshot, tuple(float(v) for v in request.start_joints), deadline),
                **self.search_policy.schedule_inputs(schedule, frontier_ranking),
                **(dict(solution_score=solution_score, adjacent_depth_regions=not priority,
                        layout_area_tolerance_cells=frontier_ranking.layout_area_tolerance_cells)
                   if frontier_ranking is not None else {}))
            trace.extend(result.trace)
            if stopped(): return finish('CANCELLED_OR_DEADLINE')
            if result.status != 'PLAN_READY' or result.plan is None:
                return finish(result.status)
            final_plan = result.plan
            selected = getattr(result, 'candidate', None) or selected
            if postprocess is not None:
                improved = timing.call('carry_postprocess', postprocess, final_plan, selected,
                    result.carry_constraint_spans, deadline, trace)
                if improved is None:
                    if finalize is None:return finish('POSTPROCESS_INPUT_INVALID_OR_STOPPED')
                    # The old certificate is not current execution authority.
                    # Existing map finalization may recertify this unchanged
                    # geometric seed against its latest captured scene.
                    trace.append(('postprocess_invalidated', 'REQUIRES_LATEST_MAP_FINALIZATION'))
                else:
                    final_plan = improved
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
