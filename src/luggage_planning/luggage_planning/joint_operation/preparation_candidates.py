"""Per-request candidate production, admission and materialization state.

The preparation callback owns input validation and finalization. This producer
owns resumable contact/frontier cursors, candidate accounting and selection.
"""
from __future__ import annotations

from dataclasses import dataclass
from collections import deque
import hashlib
import math
from functools import lru_cache
from typing import Callable, TYPE_CHECKING

from .frontier_inputs import attachment_digest
from .proposal_group_reuse import CompletedProposalGroups
from .demand_groups import DemandGroups
from .contact_search import ContactSearchCache
from .search_accounting import SearchAccounting
from .search_evidence import PreparationSearchEvidence
from .preparation_profile import StageTimings
from .candidates import CandidateBindingContext
from .search_schedule import SearchSchedule
from luggage_perception.observed_suction_domain import ObservedSuctionDomain

if TYPE_CHECKING:
    from .preparation import JointOperationPreparation, PreparationInputs

from luggage_planning.joint_operation.candidates import propose_contacts
from luggage_planning.joint_operation.placement_batches import placement_stream, interleave_candidate_streams
from luggage_planning.joint_operation.candidate_geometry import materialize_candidate
from luggage_planning.joint_operation.placement_coverage import group_placements_by_region
from luggage_planning.joint_operation.orientations import search_orientation
from luggage_planning.joint_operation.search_schedule import pose_key, diverse_members
from luggage_planning.joint_operation.placement_frontier import FrontierCursor, rank_placements, is_floor_placement, pair_boundary_groups
from luggage_planning.joint_operation.contracts import DIRECTED_CONTACT_REVERSALS
from luggage_planning.placement_prior.contracts import PlacementCandidate, Transform, Snapshot



@dataclass
class PreparationCandidateSource:
    owner: JointOperationPreparation
    accounting: SearchAccounting
    binding: CandidateBindingContext
    bound_prefilter: object
    cancelled: Callable[[], bool]
    contact_cache: ContactSearchCache
    compact_groups_completed: CompletedProposalGroups
    demand_groups: DemandGroups | None
    quality_port: object
    domain: ObservedSuctionDomain
    frontier_ranking: object
    inputs: PreparationInputs
    placements: tuple
    planning_deadline: float
    priority: bool
    ranking_surface: object
    request: object
    schedule: SearchSchedule
    search_evidence: PreparationSearchEvidence
    snapshot: Snapshot
    stopped: Callable[[], bool]
    timing: StageTimings
    trace: list
    unresolved: list

    def __post_init__(self):
        self.frontier_cache = {}
        self.coverage_cache = {}
        self.coverage_bounds = {}
        self.source = None
        frame = self.snapshot.world_from_container
        ranking = self.frontier_ranking

        @lru_cache(maxsize=4096)
        def pose_prefix(container_from_box):
            # Match the scored placement's round trip at cell boundaries.
            pose = frame.inverse().compose(frame.compose(container_from_box))
            return ranking.priority_prefix(PlacementCandidate("nominal-prefix", pose))

        self.pose_prefix = pose_prefix
        self.tried_bound = set()
        self.selected = None
        floor_slots = tuple(p for p in self.placements if self.floor(p))
        upper_slots = tuple(p for p in self.placements if not self.floor(p))
        self.schedule.configure(slots=self.request.candidate_limit,
            native=getattr(self.owner.planner, 'max_candidates', 16),
            branches=getattr(self.owner.planner, 'max_branch_attempts', 8),
            upper_present=bool(upper_slots))
        self.floor_regions = self.timing.call('placement_region_index',
            group_placements_by_region, floor_slots, self.region)
        self.upper_regions = self.timing.call('placement_region_index',
            group_placements_by_region, upper_slots, self.region)
        self.schedule.regions.update(self.floor_regions)
        self.schedule.regions.update(self.upper_regions)
        for placement in self.placements:
            self.register(placement)

    def register(self, placement):
        region = (math.floor((self.frontier_ranking.hull.half_x-
            placement.container_from_box.translation[0])/self.frontier_ranking.region_width+1e-9)
            if self.frontier_ranking is not None else None)
        self.accounting.register(placement,floor=self.floor(placement),region=region)

    def floor(self, placement):
        return self.inputs.placement_admission is None or is_floor_placement(
            placement, self.domain.box_wdh, self.ranking_surface)

    def classify_region(self, placement):
        return (self.frontier_ranking.region_key(placement) if self.frontier_ranking is not None
                else (False, 0, 0))

    def region(self, placement):
        return self.timing.call('region_classification', self.classify_region, placement)

    def check_stop(self):
        return (self.stopped() or self.schedule.stopped()
                or self.owner.clock() >= self.schedule.production_deadline)

    def bind(self, prepared, placement):
        self.timing.unit = placement.slot_id
        if self.inputs.manual_side_pose is not None:
            return self.timing.call('candidate_geometry', prepared.bind, placement, depth_up=True)
        return self.timing.call('candidate_geometry',prepared.bind, placement)

    def nominal_prefix(self, target):
        # Request-scoped, bounded, exact pose reuse; IDs do not affect
        # these two preference fields. Never cache incumbent decisions.
        return self.pose_prefix(target.container_from_box)

    def reject_nominal(self, target, *, stage, required_prefixes=()):
        if not self.priority or self.frontier_ranking is None:
            return False
        return self.owner.search_policy.rejects_layout_prefix(self.source, self.nominal_prefix(target),
            target.slot_id, stage=stage, required_prefixes=required_prefixes)

    def reject_frontier_group(self, rows, required_prefixes):
        if not self.priority or self.frontier_ranking is None:
            return False
        # Exact minimum over all row members. Keep dependent retained
        # proposals unless their separately computed best prefix loses.
        prefix = min(self.nominal_prefix(target) for target in rows)
        group_id = 'frontier-row-'+hashlib.sha256(
            repr(tuple(target.slot_id for target in rows)).encode()).hexdigest()
        return self.owner.search_policy.rejects_layout_group(self.source, prefix, group_id,
            group_size=len(rows), required_prefixes=required_prefixes)

    def frontier_groups(self, contact, placement, rank, prepared):
        geometry = self.bind(prepared, placement).predicted_attachment
        is_floor = self.floor(placement)
        region_key = self.region(placement)
        key = (attachment_digest(geometry), region_key)
        layer_slots = (self.floor_regions if is_floor else self.upper_regions).get(region_key, ())
        if key not in self.frontier_cache:
            # A boundary can seed a better retained continuation. Do not
            # remove it unless the entire source pool's best prefix loses.
            required_prefixes = ((min(self.nominal_prefix(p) for p in layer_slots),)
                if self.priority and self.frontier_ranking is not None and layer_slots else ())
            self.frontier_cache[key] = dict(cursor=FrontierCursor(layer_slots, geometry,
                self.inputs.placement_admission, ranking=self.frontier_ranking, region=region_key[2],
                reject_candidate=lambda target:self.reject_nominal(target, stage='frontier_pre_admission',
                    required_prefixes=required_prefixes),
                reject_group=lambda rows:self.reject_frontier_group(rows, required_prefixes)), groups=[],
                accepted=[], checked=0, paired_poses=set())
        state = self.frontier_cache[key]
        cursor, groups = state['cursor'], state['groups']
        index = 0
        while True:
            while index < len(groups):
                yield groups[index]
                index += 1
            if cursor.exhausted:return
            if self.stopped() or self.owner.clock() >= self.planning_deadline:return
            batch = self.timing.call('placement_frontier',cursor.advance,
                128-state['checked'],stop_requested=self.check_stop)
            state['accepted'].extend(batch.new_placements)
            state['checked'] += batch.proposed_count
            self.trace.append(('placement_frontier_progress',attachment_digest(geometry),is_floor,
                dict(proposed=batch.proposed_count,rejected=batch.rejected_count,
                    raw_generated=batch.raw_generated_count,admission_checks=batch.admission_count,
                    pending=batch.pending_count,buffered=batch.buffered_count,
                    preference_pruned=batch.pruned_in_visit,
                    group_pruned=batch.group_pruned_in_visit,
                    total_preference_pruned=batch.preference_pruned_count,
                    exhausted=batch.exhausted)))
            if state['checked'] >= 128 or cursor.exhausted:
                ordered = self.timing.call('frontier_ranking_sort', rank_placements, state['accepted'],self.domain.box_wdh,self.ranking_surface,
                    ranking=self.frontier_ranking)
                new_groups = self.timing.call('frontier_continuations',pair_boundary_groups,
                    ordered,layer_slots,geometry,self.inputs.placement_admission,
                    ranking=self.frontier_ranking,stop_requested=self.stopped,seen_poses=state['paired_poses'],
                    reject_candidate=lambda target:self.reject_nominal(target, stage='continuation_pre_admission'))
                for group in new_groups:
                    for target in group:self.register(target)
                groups.extend(new_groups)
                self.trace.append(('placement_frontier',attachment_digest(geometry),is_floor,state['checked'],
                    state['checked']-len(state['accepted']),cursor.ranking.region_width,
                    not cursor.exhausted,[p.slot_id for p in ordered]))
                state['accepted'],state['checked'] = [],0
            # Shared pending window belongs to the cursor, not a consumer:
            # another placement stream may resume it after this yield.
            yield None

    def target_groups(self, contact, placement, rank, prepared):
        """Keep the first choice, then explore frontier and interior together.

        A contact is measured at pickup. Rebinding it to another target
        already underlies frontier generation; every interior binding
        passes exactly the same admission and native checks.
        """
        from .placement_coverage import progressive_placements
        from .search_schedule import interleave_work
        yield (placement,)
        key = self.region(placement)
        if key not in self.coverage_cache:
            rows = (self.floor_regions if self.floor(placement) else self.upper_regions).get(key, ())
            self.coverage_cache[key] = self.timing.call('placement_coverage',
                lambda:tuple(progressive_placements(rows)))
            if self.priority and self.frontier_ranking is not None:
                from .layout_bounds import FiniteLayoutBound
                self.coverage_bounds[key] = self.timing.call('retained_group_bound',
                    FiniteLayoutBound.from_placements, self.coverage_cache[key],
                    self.nominal_prefix, namespace='retained-group')
        def retained():
            # Every member is known and frozen. Recheck the live
            # incumbent; no cached rejection or geometric claim.
            bound = self.coverage_bounds.get(key)
            if bound is not None and self.owner.search_policy.rejects_layout_group(
                    self.source, bound.prefix, bound.group_id, group_size=bound.count,
                    required_prefixes=(), stage='retained_group_pre_binding'):
                return
            yield from ((p,) for p in self.coverage_cache[key])
        geometry = self.bind(prepared, placement).predicted_attachment
        def compact_groups_with_stop(producer_stop):
            # Exact producer inputs plus the existing downstream
            # binding duplicate identity. Query IDs do not participate
            # in tried_bound; a changed contact witness still must run.
            pose = placement.container_from_box
            group_key = (attachment_digest(geometry), contact.quality.evidence_sha256,
                pose.translation[2], pose.quaternion_xyzw,
                self.frontier_ranking.region_key(placement))
            proposals = iter(self.compact_groups_completed.rows(group_key,
                lambda stop:self.owner.search_policy.compact_placements(placement, geometry,
                    self.inputs.placement_admission, self.frontier_ranking, stop_requested=stop),
                producer_stop))
            sentinel = object()
            try:
                while True:
                    first = self.timing.call('compact_placements', next, proposals, sentinel)
                    if first is sentinel:
                        break
                    second = self.timing.call('compact_placements', next, proposals, None)
                    yield (first,) if second is None else (first, second)
            finally:
                proposals.close()
        if self.demand_groups is None:
            yield from interleave_work((compact_groups_with_stop(self.check_stop), retained(),
                                         self.frontier_groups(contact, placement, rank, prepared)))
        else:
            # Compact producers depend on z/quaternion/region, while
            # retained/frontier producers use the complete region pool.
            # Include the exact downstream binding duplicate identity.
            shared = (attachment_digest(geometry), contact.quality.evidence_sha256, key)
            pose = placement.container_from_box
            compact_key = ('compact', shared, pose.translation[2], pose.quaternion_xyzw)
            yield from interleave_work((
                self.demand_groups.rows(('retained', shared), lambda stop:retained(), self.check_stop),
                self.demand_groups.rows(compact_key, lambda stop:
                    compact_groups_with_stop(stop), self.check_stop),
                self.demand_groups.rows(('frontier', shared), lambda stop:
                    self.frontier_groups(contact, placement, rank, prepared), self.check_stop)))

    def admitted_candidates(self, contact, targets, rank, prepared):
        admitted = []
        for target in targets:
            self.register(target)
            if self.stopped() or self.owner.clock() >= self.planning_deadline:return
            # Validate/reuse the frozen contact part before allocating
            # any target transforms. This is exactly the old bound key.
            bound_key = prepared.duplicate_key(target)
            if self.inputs.placement_admission is not None and bound_key in self.tried_bound:
                yield None
                continue
            self.tried_bound.add(bound_key)
            # The nominal prefix needs no grasp or attachment. Avoid
            # constructing a binding already proven unable to improve.
            # Unsupported orientations retain their existing rejection path.
            if self.frontier_ranking is not None and self.owner.search_policy.allows(target) and self.reject_nominal(
                    target, stage="pre_binding"):
                yield None
                continue
            candidate = self.bind(prepared,target)
            # The lazy producer runs only after source construction and
            # planner-owned incumbent wiring. Apply the identical bound
            # before geometric admission and its replay evidence cost.
            if self.owner.search_policy.rejects_layout_before_admission(self.source, (candidate, target)):
                yield None
                continue
            # Only a fully bound target has the exact attachment-aware
            # eight-dimensional score. A nominal proposal can generate
            # better compact/frontier children, so never prune its
            # producer or contact stream using this target's score.
            if (self.priority and self.frontier_ranking is not None
                    and getattr(self.source, 'prune_certified_layout_ties', False)
                    and not self.source.adjacent_regions
                    and self.source.incumbent_score() is not None
                    and self.owner.search_policy.allows(target)
                    and self.source.reject_certified_layout(
                        self.solution_score(candidate, stage='pre_admission'),
                        candidate.candidate_id, stage='pre_admission')):
                yield None
                continue
            admission = self.inputs.directed_study or self.inputs.placement_admission
            if admission is not None:
                verdict = self.timing.call('bound_placement_admission',admission,candidate)
                self.trace.append(('bound_placement_admission',candidate.candidate_id,verdict))
                self.accounting.branch(candidate,target,status=('admitted_not_materialized'
                    if verdict['accepted'] else 'admission_refused'),reason=verdict['reason'])
                if not verdict['accepted']:
                    yield None
                    continue
            hint_key = ()
            lookup = getattr(self.owner.atlas, 'rank_bound', None)
            if lookup is not None:
                hint_key, hint = self.timing.call('atlas_rank_hint', lookup, candidate, self.snapshot)
                self.trace.append(('atlas_rank_hint', candidate.candidate_id, hint))
            admitted.append((hint_key, len(admitted), candidate, target))
        # Hint ordering is bounded by this target group, never a gate.
        for _, _, candidate, target in sorted(admitted, key=lambda row: row[:2]):
            while self.check_stop():
                if self.stopped() or self.owner.clock() >= self.planning_deadline:return
                yield None
            if self.frontier_ranking is not None:
                gap = self.frontier_ranking.side_gap(target)
                self.trace.append(('placement_layout', candidate.candidate_id, dict(
                    source=('compact' if target.slot_id.startswith('compact-') else
                            'frontier' if target.slot_id.startswith('frontier-') else 'retained'),
                    gap_m=gap.distance_m, overlap_m=gap.overlap_m,
                    gap_source=gap.source)))
            yield candidate, target

    def candidates_for_placement(self, placement, groups):
        self.timing.unit = placement.slot_id
        self.accounting.attempt(placement)
        self.trace.append(('placement_attempt', groups, placement.slot_id,
            placement.container_from_box.translation,
            'FIRST_RANKED_PROPOSAL' if groups == 1 else 'PRIOR_PROPOSALS_NO_COMPLETE_PLAN'))
        target_box = self.snapshot.world_from_container.compose(placement.container_from_box)
        streams = []
        for contact_index,opposite in enumerate(DIRECTED_CONTACT_REVERSALS):
            hint = self.inputs.world_from_reference_tool
            if opposite:
                hint = hint.compose(Transform((0.,0.,0.),(0.,0.,1.,0.)))
            streams.append(propose_contacts(self.domain,self.owner.model,
                query_id=placement.slot_id+':heading-'+str(contact_index),
                world_from_place_box=target_box,desired_world_from_tool=hint,
                max_center_checks=self.owner.max_center_checks,
                max_proposals=self.owner.max_contact_proposals_per_direction,
                search_cache=self.contact_cache, stop_requested=self.check_stop,
                depth_up=self.inputs.manual_side_pose is not None))
        for contact_round in range(self.owner.max_contact_proposals_per_direction):
            self.timing.unit = placement.slot_id
            if self.stopped() or self.owner.clock() >= self.planning_deadline:return
            proposed = []
            awaiting = list(streams)
            while awaiting:
                stream = awaiting[0]
                proposal = self.timing.call('contact_proposal',next,stream,None)
                if proposal is None:
                    awaiting.pop(0)
                    continue
                self.search_evidence.proposal(proposal)
                self.trace.append((proposal.query_id,proposal.reason,proposal.checked_centres))
                if proposal.reason == 'CONTACT_SEARCH_INTERRUPTED':
                    if self.floor(placement):self.schedule.floor_work_limited = True
                    # Keep this exact contact cursor and any earlier
                    # proposal in the round until this layer resumes.
                    yield None
                    if self.stopped() or self.owner.clock() >= self.planning_deadline:return
                    continue
                awaiting.pop(0)
                if proposal.unresolved_probe is not None:
                    self.unresolved.append(proposal.unresolved_probe.to_message(placement,self.snapshot,
                        self.request.request_id,proposal.checked_centres))
                if proposal.reason == 'OBSERVED_FOOTPRINT_PROPOSAL':proposed.append(proposal)
            if not proposed:
                yield None
                break
            self.trace.append(('contact_round',placement.slot_id,contact_round,
                placement.container_from_box.translation))
            evidence = self.timing.call('contact_quality',self.quality_port.evaluate,self.domain,self.request.detection,
                [p.to_message() for p in proposed],self.owner.model,
                deadline=min(self.schedule.active_deadline,self.schedule.production_deadline),cancelled=self.cancelled,
                retained_observation=self.inputs.retained_observation)
            self.search_evidence.quality(evidence)
            self.trace.append((placement.slot_id,evidence.reason,evidence.verdicts))
            if not evidence.complete:
                yield None
                continue
            if self.inputs.placement_admission is None:
                for rank,contact in enumerate(evidence.contacts):
                    prepared = self.timing.call('contact_binding', self.binding.for_contact, contact, rank=rank)
                    yield from self.admitted_candidates(contact,(placement,),rank,prepared)
                continue
            # Contact and target associations never make atomic work groups.
            def contact_work(contact, rank):
                if self.stopped() or self.owner.clock() >= self.planning_deadline:return
                prepared = self.timing.call('contact_binding', self.binding.for_contact, contact, rank=rank)
                for targets in self.target_groups(contact, placement, rank, prepared):
                    if self.stopped() or self.owner.clock() >= self.planning_deadline:return
                    if targets is None:
                        yield None
                    else:
                        yield from self.admitted_candidates(contact, targets, rank, prepared)
            from luggage_planning.joint_operation.search_schedule import interleave_work
            yield from interleave_work(contact_work(contact, rank)
                for rank, contact in enumerate(evidence.contacts))

    def streams(self, buckets):
        # At most two active placement producers per region. Reuse the
        # frozen membership index without classifying the layer again.
        def regional_work(members):
            def category(placement):
                pose = placement.container_from_box
                transverse = min(2, max(0, int(3 * (pose.translation[1] +
                    self.frontier_ranking.hull.half_y) / (2 * self.frontier_ranking.hull.half_y))))
                return pose_key(pose)[3:], transverse
            remaining = iter(members if self.demand_groups is not None else diverse_members(members, category))
            pending = deque()
            exhausted = False
            try:
                while pending or not exhausted:
                    if len(pending) < 2 and not exhausted:
                        placement = next(remaining, None)
                        if placement is None:
                            exhausted = True
                        else:
                            pending.append(self.candidates_for_placement(placement, 1))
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

    def raw_candidates(self):
        if self.inputs.placement_admission is None:
            return interleave_candidate_streams(
                (self.candidates_for_placement(p, i+1) for i, p in enumerate(placement_stream(
                    self.placements, min(self.request.candidate_limit, self.owner.placement_batch_size), self.trace))),
                len(DIRECTED_CONTACT_REVERSALS), self.trace)
        return self.schedule.candidates(self.streams(self.floor_regions), self.streams(self.upper_regions))

    def screen_position(self, row):
        bound, target = row
        self.timing.unit = target.slot_id
        if self.bound_prefilter is not None:
            screened = self.timing.call('bound_target_prefilter', self.bound_prefilter, bound)
            if screened.rejected:
                self.accounting.branch(bound, target, status='geometry_prefilter_rejected', reason=screened.reason)
                self.trace.append(('candidate_prefilter_rejected', bound.candidate_id, screened.record()))
                return False
        return True

    def materialize_position(self, row):
        bound, target = row
        self.timing.unit = target.slot_id
        materialize = (self.inputs.directed_study.materialize if self.inputs.directed_study
                       else materialize_candidate)
        candidate = self.timing.call('candidate_scenes', materialize,
            self.snapshot, bound, pickup_object_id=self.inputs.pickup_object_id)
        prefilter = getattr(getattr(self.owner.planner, 'endpoints', None), 'prefilter', None)
        if prefilter is not None and self.bound_prefilter is None:
            screened = self.timing.call('candidate_prefilter', prefilter, candidate,
                request_id=self.request.request_id,
                deadline=self.owner.search_policy.candidate_deadline(self.schedule, self.planning_deadline),
                cancelled=self.cancelled)
            if screened.rejected:
                self.accounting.branch(candidate, target, status='geometry_prefilter_rejected',
                                  reason=screened.reason)
                self.trace.append(('candidate_prefilter_rejected', candidate.candidate_id, screened.record()))
                return None
        if self.stopped():return
        if self.owner.clock() >= self.owner.search_policy.candidate_deadline(self.schedule, self.planning_deadline):
            # Scene construction/prefiltering can finish after
            # this region's slice. Let the scheduler advance;
            # no native opportunity or Atlas work occurred.
            self.accounting.branch(candidate, target, status='time_deferred',
                              reason='CANDIDATE_SLICE_EXPIRED')
            self.trace.append(('candidate_prefilter_deferred', candidate.candidate_id,
                          'CANDIDATE_SLICE_EXPIRED'))
            return None
        # A proven geometric rejection spent no native search
        # opportunity. Charge position/native quotas only once
        # this candidate can actually reach the native planner.
        if self.inputs.placement_admission is not None and not self.schedule.admit_pose(target.container_from_box,
                layer="floor" if self.floor(target) else "upper"):
            self.schedule.floor_work_limited |= self.floor(target)
            self.schedule.terminal_reason = 'SLOTS_CAP'
            return
        if self.inputs.placement_admission is not None and not self.owner.search_policy.charge_native(self.schedule):
            self.schedule.terminal_reason = 'NATIVE_CAP'
            return
        if self.owner.atlas is not None:
            candidate, atlas_trace = self.timing.call('atlas_augmentation', self.owner.search_policy.augment,
                self.owner.atlas, candidate, request_id=self.request.request_id,
                deadline=self.owner.search_policy.candidate_deadline(self.schedule, self.planning_deadline),
                cancelled=self.cancelled, clock=self.owner.clock)
            self.trace.extend(atlas_trace)
        self.selected = candidate
        self.accounting.branch(candidate, target, status='native_candidate')
        self.owner.search_policy.native_opportunity(self.schedule, self.region(target))
        orientation = search_orientation(target.container_from_box, self.inputs.manual_side_pose)
        self.schedule.candidate_groups[candidate.candidate_id] = (*self.region(target), orientation.value)
        self.search_evidence.candidate_yielded()
        self.trace.append(('candidate_scheduled', candidate.candidate_id,
            'floor' if self.floor(target) else 'upper',
            min(self.schedule.current_candidate_deadline, self.schedule.improvement_deadline)))
        self.trace.append(('candidate_region', candidate.candidate_id, self.region(target),
                      pose_key(target.container_from_box)))
        return candidate

    def scored_placement(self, candidate):
        # Both optimistic prefix and final score consume this exact
        # reconstruction, including floating-point cell boundaries.
        pose = self.snapshot.world_from_container.inverse().compose(candidate.world_from_settled_box)
        return PlacementCandidate(candidate.candidate_id, pose)

    def solution_score(self, candidate, *, stage="certified"):
        placement = self.scored_placement(candidate)
        pose = placement.container_from_box
        if self.priority:
            score, detail = self.frontier_ranking.evaluate(
                placement, candidate.predicted_attachment,
                self.inputs.placement_admission)
            self.trace.append(('placement_policy_score', stage, candidate.candidate_id, detail))
            return score
        score = self.frontier_ranking.solution_key(PlacementCandidate(candidate.candidate_id, pose))
        if self.inputs.boundary_voxels is None:
            return (*score[:3], 0, *score[3:])
        from luggage_packing.attachment_geometry_adapter import placement_geometry
        geometry = placement_geometry(candidate.predicted_attachment)
        centre, axes = geometry.at_release(pose.translation, pose.quaternion_xyzw,
            self.inputs.placement_admission.release_gap_m)
        overlap = self.inputs.boundary_voxels.overlap_count(centre,
            geometry.conservative_dimensions_wdh, axes, self.inputs.placement_admission.margin)
        self.trace.append((stage+'_hull_boundary_voxels', candidate.candidate_id, overlap))
        return (*score[:3], overlap, *score[3:])
