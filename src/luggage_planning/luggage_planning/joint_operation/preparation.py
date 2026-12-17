"""Whole-operation preparation callback core; no execution or map-write effects."""
from .frozen_scene import request_scenes
from .frontier_inputs import request_frontier_inputs
from .proposal_group_reuse import CompletedProposalGroups
from dataclasses import dataclass, replace
from .preparation_candidates import PreparationCandidateSource
import hashlib
import json
import math
import time

from luggage_perception.ros_suction_domain import require_matching_detection
from luggage_planning.joint_operation.adapters import operation_plan_to_message
from luggage_planning.joint_operation.candidates import CandidateBindingContext, group_placement_positions
from luggage_planning.joint_operation.contact_search import ContactSearchCache
from luggage_planning.joint_operation.search_accounting import SearchAccounting
from luggage_planning.joint_operation.placement_frontier import rank_placements, FrontierRanking
from luggage_planning.joint_operation.contracts import OperationIdentity, MAX_PLACEMENT_CANDIDATES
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
    vertical: object = None
    directed_study: object = None

    def __post_init__(self):
        placements = tuple(self.placements)
        if (type(self.snapshot) is not Snapshot or type(self.domain) is not ObservedSuctionDomain
                or type(self.world_from_reference_tool) is not Transform
                or not isinstance(self.pickup_object_id,str) or not self.pickup_object_id.strip()
                or any(type(slot) is not PlacementCandidate for slot in placements)):
            raise ValueError('typed pinned operation inputs required')
        object.__setattr__(self,'placements',placements)
        if self.manual_side_pose is not None and (
                self.placement_admission is not None or self.vertical is not None
                or placements != (self.directed_study.target.placement(),)):
            raise ValueError('STUDY_TARGET_MISMATCH')

    @property
    def manual_side_pose(self):
        return self.directed_study.manual_side_pose if self.directed_study is not None else None


class JointOperationPreparation:
    def __init__(self, contacts, planner, contact_model, envelope_limits, *,
                 max_center_checks, max_contact_proposals_per_direction=2,
                 atlas=None, atlas_unavailable_reason='ATLAS_UNAVAILABLE_ONLINE_IK',
                 placement_batch_size=4,
                 budget=None, search_policy=None, clock=time.monotonic, position_ranker=None):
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
        if position_ranker is not None and self.search_policy.configuration.mode not in ('batched', 'canonical'):
            raise ValueError('POSITION_RANKER_REQUIRES_BATCHED_SEARCH')
        self.position_ranker = position_ranker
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
                adopted=final_plan.candidate_id if response.success else None)))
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
            make_prefilter = getattr(getattr(self.planner, 'endpoints', None), 'make_bound_prefilter', None)
            bound_prefilter = (timing.call('bound_prefilter_scene', make_prefilter,
                snapshot, inputs.pickup_object_id) if make_prefilter is not None else None)

            schedule = self.search_policy.make_schedule(began=began, planning_deadline=planning_deadline,
                clock=self.clock, cancelled=cancelled, trace=trace)
            side_pose = inputs.manual_side_pose

            def allowed(placement):
                if side_pose is not None:
                    return placement.container_from_box == side_pose
                return self.search_policy.allows(placement)

            placements = group_placement_positions(tuple(p for p in inputs.placements if allowed(p)))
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
            candidates = PreparationCandidateSource(
                owner=self,
                accounting=accounting,
                binding=binding,
                bound_prefilter=bound_prefilter,
                cancelled=cancelled,
                contact_cache=contact_cache,
                compact_groups_completed=compact_groups_completed,
                demand_groups=demand_groups,
                quality_port=quality_port,
                domain=domain,
                frontier_ranking=frontier_ranking,
                inputs=inputs,
                placements=placements,
                planning_deadline=planning_deadline,
                priority=priority,
                ranking_surface=ranking_surface,
                request=request,
                schedule=schedule,
                search_evidence=search_evidence,
                snapshot=snapshot,
                stopped=stopped,
                timing=timing,
                trace=trace,
                unresolved=unresolved,
            )
            if stopped(): return finish('CANCELLED_OR_DEADLINE')
            from luggage_planning.joint_operation.search_keys import input_key
            from luggage_planning.joint_operation.position_batches import placement_position_key
            support_context_key = input_key("batch-support-context", snapshot.identity)

            def observe_positions():
                from .admission_replay import digest
                from .position_ranking import PositionObservation
                config = self.search_policy.configuration
                return PositionObservation(
                    geometry_hash=identity.geometry_hash, snapshot_id=identity.snapshot_id,
                    map_revision=identity.map_revision, observation_id=identity.observation_id,
                    observation_stamp_ns=identity.observation_stamp_ns, generation=identity.generation,
                    box_wdh=domain.box_wdh, domain_sha256=digest(domain),
                    admission_snapshot_sha256=getattr(inputs.placement_admission, '_snapshot_sha256', None) or '',
                    search_mode=config.mode, placement_policy=config.placement_policy,
                    configuration_id=config.identity)

            source = self.search_policy.candidate_source(candidates.raw_candidates(),
                position_ranker=self.position_ranker, request_id=identity.request_id,
                observation=observe_positions, observed_domain=domain,
                key=lambda row:placement_position_key(row[1].container_from_box, support_context_key,
                                                      manual_side_pose=side_pose),
                score=lambda row:candidates.solution_score(row[0], stage='proposal') if frontier_ranking is not None else (),
                optimistic_score=(lambda row:frontier_ranking.priority_prefix(candidates.scored_placement(row[0])))
                    if priority and frontier_ranking is not None else None,
                screen=candidates.screen_position, materialize=candidates.materialize_position, clock=self.clock,
                deadline=planning_deadline, cancelled=cancelled, trace=trace, schedule=schedule,
                allowed=lambda row:allowed(row[1]),
                layer=lambda row:"floor" if candidates.floor(row[1]) else "upper",
                adjacent_regions=frontier_ranking is not None and not priority,
                area_tolerance_cells=frontier_ranking.layout_area_tolerance_cells if frontier_ranking is not None else 0)
            candidates.source = source
            producer_state = {}
            if demand_groups is not None: producer_state['demand_groups'] = demand_groups.entries
            if quality_port is not self.contacts: producer_state['quality'] = quality_port.entries
            if producer_state: source.producer_state = producer_state
            planner_inputs = self.search_policy.planner_inputs(
                identity, snapshot, tuple(float(v) for v in request.start_joints), deadline)
            if side_pose is not None and 'search_context' in planner_inputs:
                planner_inputs['search_context'] = replace(planner_inputs['search_context'],
                                                           manual_side_pose=side_pose)
            result = self.planner.prepare(identity,tuple(float(v) for v in request.start_joints),source,
                budget_s=max(1e-9,deadline-self.clock()),absolute_deadline=deadline,cancelled=cancelled,
                candidate_deadline=lambda candidate:self.search_policy.candidate_deadline(schedule, planning_deadline),
                **planner_inputs,
                **self.search_policy.schedule_inputs(schedule, frontier_ranking),
                **(dict(solution_score=candidates.solution_score, adjacent_depth_regions=not priority,
                        layout_area_tolerance_cells=frontier_ranking.layout_area_tolerance_cells)
                   if frontier_ranking is not None else {}))
            trace.extend(result.trace)
            if stopped(): return finish('CANCELLED_OR_DEADLINE')
            if self.position_ranker is not None and source.ranking_error is not None:
                return finish('POSITION_RANKING_FAILED:' + source.ranking_error)
            if result.status != 'PLAN_READY' or result.plan is None:
                return finish(result.status)
            final_plan = result.plan
            selected = getattr(result, 'candidate', None) or candidates.selected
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
            if inputs.directed_study is not None:
                inputs.directed_study.retain(final_plan, selected)
                response.success = True
                return finish('STUDY_CANDIDATE')
            output_identity = final_plan.identity if finalize is not None else identity
            message = operation_plan_to_message(final_plan,output_identity,final_plan.plan_digest)
            if stopped(): return finish('CANCELLED_OR_DEADLINE')
            response.plan,response.success = message,True
            return finish('PLAN_READY')
        except (TypeError,ValueError,RuntimeError) as error:
            trace.append(('input',type(error).__name__,str(error)))
            return finish('INVALID_PREPARATION_INPUT:'+str(error))
