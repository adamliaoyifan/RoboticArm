"""A candidate cursor retains local witnesses and route work across visits."""
from .tracked_memory import TrackedDict, TrackedRecord, TrackedSet

from dataclasses import dataclass, field, replace
from .direct_dependencies import DirectDependencies

from luggage_planning.joint_operation.native_work import NativeWork, SearchPause, native_work
from luggage_planning.joint_operation.planner import (
    LocalJointBranch, _connection_rows, certificate_matches, timed_operation_leg,
)
from luggage_planning.joint_operation.contracts import seal_operation_plan
from luggage_planning.joint_operation.search_steps import OperationSearchSteps
from luggage_planning.joint_operation.search_types import ResultState


@dataclass
class CandidateCursor(TrackedRecord):
    candidate: object
    group: tuple
    order: int
    iterator: object = None
    current: object = None
    progress: int = 0
    dependencies: set = field(default_factory=TrackedSet)
    finished: bool = False
    deferred_phase: str = ''
    phase_remaining: dict = field(default_factory=TrackedDict)
    attempted_pairs: set = field(default_factory=TrackedSet)
    branch_attempts: int = 0
    direct: DirectDependencies = field(default_factory=DirectDependencies)
    adopted_direct_dependencies: tuple = ()


class CandidateWorkflow:
    def __init__(self, planner, session, schedule, phases, connections, router, atlas,
                 timing, trace, retain):
        self.planner, self.session, self.schedule = planner, session, schedule
        self.phases, self.connections, self.router, self.atlas = phases, connections, router, atlas
        self.timing, self.trace, self.retain = timing, trace, retain
        self.identity = session.context.identity
        self.start = session.context.start_joints
        self.deadline = session.context.deadline
        self.cancelled = session.cancelled

    def _phase(self, cursor, phase):
        resumed = phase in cursor.phase_remaining
        indices = cursor.phase_remaining.get(phase, tuple(range(8)))
        while indices:
            result = yield native_work('local_'+phase.lower(), self.phases.solve_phase,
                cursor.candidate, phase, request_id=self.identity.request_id,
                deadline=self.schedule.deadline, cancelled=self.cancelled, seed_indices=indices,
                reuse_valid=not resumed)
            evidence = result.payload if result is not None else None
            processed = getattr(evidence, 'processed_seed_indices', ())
            remaining = tuple(index for index in indices if index not in processed)
            # An interrupted seed is not resubmitted with the same allowance.
            # New completed progress permits an explicit new attempt range.
            cursor.phase_remaining[phase] = (remaining if remaining != indices and
                not getattr(evidence, 'complete', False) else ())
            if result is not None and result.state is ResultState.VALID:
                for index, branch in enumerate(evidence.branches):
                    refs = list(cursor.direct.refs(result))
                    if phase == 'PLACE':
                        for seed_index in branch.seed_indices:
                            if seed_index < len(cursor.candidate.place_entry_seeds):
                                seed = cursor.candidate.place_entry_seeds[seed_index]
                                refs.extend(cursor.direct.seeds.get(tuple(seed.joints), ()))
                    cursor.direct.branches[result.result_id+':'+str(index)] = tuple(sorted(set(refs)))
                return tuple(LocalJointBranch(result.result_id+':'+str(index), branch.incoming, branch.outgoing)
                    for index, branch in enumerate(evidence.branches))
            self.trace.append(('local_phase_incomplete', cursor.candidate.candidate_id, phase,
                result.reason if result is not None else 'NO_RESULT', indices, tuple(processed)))
            indices = cursor.phase_remaining[phase]
            resumed = True
        return ()

    def _certificate(self, draft, candidate):
        return NativeWork('certification', self.planner.certification.certify, (draft, candidate),
            dict(deadline=self.deadline, cancelled=self.cancelled), self.planner.reserve_s)

    def work(self, cursor):
        candidate = cursor.candidate
        if self.atlas is not None:
            candidate, rows = yield from self.atlas.work(candidate,
                request_id=self.identity.request_id, deadline=self.schedule.deadline,
                cancelled=self.cancelled, clock=self.planner.clock, dependency_trace=cursor.direct)
            self.trace.extend(rows)
            cursor.candidate = candidate
        if self.planner.path_cache is not None:
            cached = self.timing.call('successful_path_lookup', self.planner.path_cache.proposal,
                                     self.identity, self.start, candidate)
            if cached is not None:
                self.trace.append(('cached_geometry_revalidation', cached.source_plan_digest,
                    cached.source_geometry_digest, candidate.predicted_attachment.digest(),
                    cached.source_acquisition_stamp_ns, self.identity.observation_stamp_ns,
                    'RECERTIFY_ORIGINAL_PATH_WITH_CURRENT_MODEL'))
                cursor.progress = 5
                receipt = yield self._certificate(cached.plan, candidate)
                if certificate_matches(receipt, cached.plan, candidate):
                    cursor.adopted_direct_dependencies = cursor.direct.rows(
                        (ref, role, ('whole_plan',)) for ref, role in cursor.direct.refs(receipt))
                    self.retain(seal_operation_plan(replace(cached.plan, certificate_id=receipt.certificate_id)), cursor)
                    return
        cursor.progress = 0
        picks = yield from self._phase(cursor, 'PICK')
        cursor.progress = 1
        places = yield from self._phase(cursor, 'PLACE')
        cursor.progress = 2
        if not picks or not places:
            self.trace.append((candidate.candidate_id, 'LOCAL_PHASE_SEARCH_INCOMPLETE'))
            return
        while picks and places:
            if (yield from self._pairs(cursor, picks, places)):
                return
            if cursor.branch_attempts >= self.planner.candidate_branch_cap:
                self.trace.append((candidate.candidate_id, 'CANDIDATE_BRANCH_CAP'))
                return
            phase = next((name for name in ('PLACE','PICK') if cursor.phase_remaining.get(name)), None)
            if phase is None:
                return
            extra = yield from self._phase(cursor, phase)
            current = places if phase == 'PLACE' else picks
            paths = {(branch.incoming,branch.outgoing) for branch in current}
            current += tuple(branch for branch in extra if (branch.incoming,branch.outgoing) not in paths)
            if phase == 'PLACE': places = current
            else: picks = current

    def _pairs(self, cursor, picks, places):
        candidate = cursor.candidate
        for pick in picks:
            options = (self.planner.branch_search.placements(pick, places, trace=self.trace)
                       if self.planner.branch_search is not None else places)
            for place in options:
                pair = ((pick.incoming,pick.outgoing),(place.incoming,place.outgoing))
                if pair in cursor.attempted_pairs:
                    continue
                if cursor.branch_attempts >= self.planner.candidate_branch_cap:
                    return False
                while not self.schedule.take('branches'):
                    yield SearchPause('PHASE_BRANCH_CAP')
                cursor.branch_attempts += 1
                cursor.attempted_pairs.add(pair)
                branch_id = candidate.candidate_id+':'+pick.branch_id+':'+place.branch_id
                cursor.progress = 2
                response = yield native_work('align', self.connections.connect,
                    candidate.scenes.pick, self.start, pick.incoming[0],
                    request_id=self.identity.request_id+':'+branch_id+':align',
                    deadline=self.schedule.deadline, cancelled=self.cancelled)
                align_response = response
                align = _connection_rows(response, self.start, pick.incoming[0])
                if align is None:
                    self.trace.append((branch_id, 'ALIGN_CONNECTION_MISS', 'THIS_PICK_ENTRY_ONLY'))
                    break
                cursor.progress = 3
                kwargs = dict(request_id=self.identity.request_id+':'+branch_id+':carry',
                              deadline=self.schedule.deadline, cancelled=self.cancelled)
                if self.router is None:
                    response = yield native_work('connection', self.connections.connect,
                        candidate.scenes.carry, pick.outgoing[-1], place.incoming[0], **kwargs)
                else:
                    response = yield from self.router.work(candidate, pick.outgoing[-1], place.incoming[0],
                                                           trace=self.trace, dependency_trace=cursor.direct, **kwargs)
                carrying = _connection_rows(response, pick.outgoing[-1], place.incoming[0])
                if carrying is None:
                    self.trace.append((branch_id, 'CARRY_CONNECTION_MISS', 'THIS_ORDERED_BRANCH_PAIR_ONLY'))
                    continue
                cursor.progress = 4
                draft = OperationSearchSteps.assemble(self.identity, candidate, self.start,
                    pick, place, align, carrying, carry_required=response.required_positions,
                    velocity_scale=self.planner.velocity_scale, acceleration_scale=self.planner.acceleration_scale,
                    time_leg=timed_operation_leg, timing=self.timing, trace=self.trace)
                cursor.progress = 5
                receipt = yield self._certificate(draft, candidate)
                if not certificate_matches(receipt, draft, candidate):
                    self.trace.append((branch_id, 'WHOLE_CHAIN_CERTIFICATION_REFUSED',
                                       getattr(receipt, 'reason', 'INVALID_RECEIPT')))
                    continue
                plan = seal_operation_plan(replace(draft, certificate_id=receipt.certificate_id))
                cursor.adopted_direct_dependencies = cursor.direct.adopted(
                    pick, place, align_response, response, receipt)
                self.trace.append((branch_id, 'PLAN_READY'))
                self.retain(plan, cursor, response.constraint_spans)
                return True
        return False
