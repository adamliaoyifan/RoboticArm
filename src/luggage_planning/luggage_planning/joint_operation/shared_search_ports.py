"""Request-owned adapters; cached results retain their original RPC identity."""
from .tracked_memory import TrackedDict

from dataclasses import dataclass, replace

from luggage_planning.joint_operation.connection import GeometricConnection
from luggage_planning.joint_operation.phase_endpoints import build_phase_query
from luggage_planning.joint_operation.planner import LocalEndpointEvidence, LocalJointBranch, _connection_rows
from luggage_planning.joint_operation.search_keys import attempt_key, connection_key, phase_key, input_key
from luggage_planning.joint_operation.search_session import WorkOutcome
from luggage_planning.joint_operation.search_types import ResultState


def failed_backend_outcome(native, submitted_before, request_id, error):
    """A response/adapter exception must not erase an already submitted RPC."""
    calls = 1 if submitted_before is None else native.submitted_calls-submitted_before
    original = getattr(native,'last_request_id','') or request_id
    return WorkOutcome(ResultState.INCOMPLETE, reason='BACKEND_ERROR:'+type(error).__name__+':'+str(error),
        source_refs=(original,) if calls else (), backend_calls=calls, producer_request_id=original)


@dataclass(frozen=True)
class PreparedPhaseInput:
    candidate: object
    phase: str
    query_cdr: bytes
    witness: str
    entry_seeds: tuple


class SharedPhasePort:
    def __init__(self, session, native):
        self.session, self.native = session, native
        self.max_query_s = native.max_query_s
        self.references = {}
        self.prepared = TrackedDict()
        session.retained_state['phase_inputs'] = self.prepared

    def _input(self, candidate, phase):
        from luggage_msgs.srv import CheckOperationLocalPhaseV1
        from rclpy.serialization import serialize_message
        key = (id(candidate), phase)
        old = self.prepared.get(key)
        if old is not None:
            assert old.candidate is candidate
            return old
        options = ({'scene_identity': self.session.input_keys.scene_message}
                   if self.session.input_keys.identity_reuse else {})
        query = build_phase_query(candidate, phase, request_id='prepared-input', budget_s=1., **options)
        # snapshot_id binds every field consumed by the local checker. Its v2
        # scene component comes from the actual payload-stripped query scene.
        witness = (input_key('local-phase-v2', self.session.context_key, query.snapshot_id)
                   if options else phase_key(self.session.context_key, query))
        old = PreparedPhaseInput(candidate, phase, serialize_message(query),
            witness, tuple(query.entry_seed_joints_flat))
        self.prepared[key] = old
        return old

    def work_keys(self, candidate, phase, *, budget_s, seed_indices=tuple(range(8)),
                  max_branches=2, allocation=0, **ignored):
        indices = tuple(seed_indices)
        if (not indices or len(set(indices)) != len(indices)
                or any(type(i) is not int or not 0 <= i < 8 for i in indices)
                or type(max_branches) is not int or not 1 <= max_branches <= 2):
            raise ValueError('INVALID_SEED_OR_BRANCH_BUDGET')
        prepared = self._input(candidate, phase)
        witness = prepared.witness
        return witness, attempt_key(witness, seeds=tuple(seed_indices),
            configuration=(prepared.entry_seeds, max_branches),
            budget_s=budget_s, allocation=allocation)

    def solve_phase(self, candidate, phase, *, request_id, deadline, cancelled,
                    seed_indices=tuple(range(8)), max_branches=2, allocation=0, reuse_valid=True,
                    attempt_budget_s=None, prepared_keys=None):
        session = self.session
        budget = min(self.native.max_query_s, deadline-session.clock())
        if budget <= 0 or cancelled():
            return None
        producer_id = request_id+':'+candidate.candidate_id+':'+phase+':allocation-'+str(allocation)
        prepared = self._input(candidate, phase)
        if prepared_keys is not None:
            if prepared_keys[0] != session.context_key or prepared_keys[1] != prepared.witness:
                raise ValueError('PREPARED_WORK_CONTEXT_MISMATCH')
            _, witness, attempt = prepared_keys
        else:
            witness, attempt = self.work_keys(candidate, phase, seed_indices=seed_indices,
                max_branches=max_branches, allocation=allocation,
                budget_s=budget if attempt_budget_s is None else attempt_budget_s)
        def produce():
            before = getattr(self.native, 'submitted_calls', None)
            try:
                options = {}
                if getattr(self.native, 'accepts_prepared_query', False):
                    from luggage_msgs.srv import CheckOperationLocalPhaseV1
                    from rclpy.serialization import deserialize_message
                    query = deserialize_message(prepared.query_cdr, CheckOperationLocalPhaseV1.Request)
                    query.request_id, query.budget_s = producer_id, budget
                    query.seed_indices, query.max_branches = list(seed_indices), max_branches
                    options['prepared_query'] = query
                result = self.native.solve_phase(candidate, phase, request_id=producer_id,
                    deadline=session.context.deadline, cancelled=cancelled, query_budget_s=budget,
                    seed_indices=seed_indices, max_branches=max_branches, **options)
            except Exception as error:
                return failed_backend_outcome(self.native,before,producer_id,error)
            # No whole-phase failure can erase independently checked branches.
            return WorkOutcome(ResultState.VALID if result.valid else ResultState.INCOMPLETE,
                result, result.complete, (), result.reason, (result.request_id,),
                1 if before is None else self.native.submitted_calls-before)
        result = session.run('local_'+phase.lower(), witness, attempt, consumer=candidate.candidate_id,
            producer_id=producer_id, producer=produce, reuse_valid=reuse_valid)
        self.references.setdefault(candidate.candidate_id, set()).add(result.result_id)
        return result

    def solve(self, candidate, *, request_id, deadline, cancelled):
        pick = self.solve_phase(candidate, 'PICK', request_id=request_id, deadline=deadline, cancelled=cancelled)
        place = self.solve_phase(candidate, 'PLACE', request_id=request_id, deadline=deadline, cancelled=cancelled)
        valid = lambda result: result is not None and result.state is ResultState.VALID
        def branches(result):
            if not valid(result): return ()
            return tuple(LocalJointBranch(result.result_id+':'+str(i), branch.incoming, branch.outgoing)
                         for i, branch in enumerate(result.payload.branches))
        # This compatibility projection says both endpoint sets are available.
        # Native search completeness remains separately recorded per phase.
        ready = valid(pick) and valid(place)
        return LocalEndpointEvidence(candidate.candidate_id, candidate.scenes.pick.model_hash,
            candidate.scenes.digests, candidate.predicted_attachment.digest(), ready,
            'LOCAL_PHASE_WITNESSES_AVAILABLE' if ready else 'LOCAL_PHASE_SEARCH_INCOMPLETE',
            branches(pick), branches(place))


class SharedConnectionPort:
    def __init__(self, session, native):
        self.session, self.native = session, native
        self.max_edge_s = native.max_edge_s
        self.references = {}
        self.consumer = 'connection'
        self.last_result = None

    def work_keys(self, snapshot, start, goal, *, budget_s, path_constraints=None, allocation=0,
                  guide_positions=(), **ignored):
        from moveit_msgs.msg import Constraints
        constraints = path_constraints if path_constraints is not None else Constraints()
        witness = connection_key(self.session.context_key, snapshot, start, goal, constraints=constraints,
                                 scene_key=self.session.input_keys.scene(snapshot))
        configuration=(getattr(self.native,'attempt_configuration',()),tuple(tuple(q) for q in guide_positions))
        return witness, attempt_key(witness, budget_s=budget_s, allocation=allocation, configuration=configuration)

    def connect(self, snapshot, start, goal, *, request_id, deadline, cancelled,
                path_constraints=None, allocation=0, attempt_budget_s=None, guide_positions=(), prepared_keys=None):
        from moveit_msgs.msg import Constraints
        session = self.session
        consumer = self.consumer
        self.last_result = None
        budget = min(self.max_edge_s, deadline-session.clock())
        if budget <= 0 or cancelled():
            return GeometricConnection(False, False, 'CANCELLED_OR_DEADLINE')
        constraints = path_constraints if path_constraints is not None else Constraints()
        if prepared_keys is not None:
            if prepared_keys[0] != session.context_key:
                raise ValueError('PREPARED_WORK_CONTEXT_MISMATCH')
            _, witness, attempt = prepared_keys
        else:
            witness, attempt = self.work_keys(snapshot, start, goal,
                budget_s=budget if attempt_budget_s is None else attempt_budget_s,
                path_constraints=constraints, allocation=allocation, guide_positions=guide_positions)
        def produce():
            before = getattr(self.native, 'submitted_calls', None)
            try:
                options = dict(guide_positions=guide_positions) if guide_positions else {}
                result = self.native.connect(snapshot, start, goal, request_id=request_id,
                    deadline=deadline, cancelled=cancelled, path_constraints=path_constraints, **options)
            except Exception as error:
                return failed_backend_outcome(self.native,before,request_id,error)
            valid = _connection_rows(result, start, goal) is not None
            # A solver's exhausted seed/tree is not a geometric impossibility.
            return WorkOutcome(ResultState.VALID if valid else ResultState.INCOMPLETE,
                result, result.complete, (), result.reason, (request_id,),
                1 if before is None else self.native.submitted_calls-before)
        result = session.run('connection', witness, attempt, consumer=consumer,
            producer_id=request_id, producer=produce)
        self.last_result = result
        self.references.setdefault(consumer, set()).add(result.result_id)
        return result.payload if result.state is ResultState.VALID else GeometricConnection(
            False, False, result.reason)


def intern_candidate(session, candidate):
    scenes = candidate.scenes
    if scenes.base_identity != session.context.snapshot.identity:
        session.invalidate('CANDIDATE_FROZEN_SCENE_CHANGED')
        raise ValueError('CANDIDATE_FROZEN_SCENE_CHANGED')
    return replace(candidate, scenes=replace(scenes, **{
        phase: session.intern_scene(getattr(scenes, phase)) for phase in ('pick', 'carry', 'retreat')}))


def shared_aperture_router(router, connections):
    """Keep the same aperture, hints, geometry and repair checker explicitly."""
    if router is None:
        return None
    from luggage_planning.joint_operation.connection_repair import BoundedConnectionRepair
    repair = router.connection_repair
    if repair is not None:
        repair = BoundedConnectionRepair(connections, repair.checker, max_repairs=repair.max_repairs,
            guide_factory=repair.guide_factory, clock=repair.clock)
    return type(router)(router.aperture, router.model, router.ik, connections,
        max_points=router.max_points, max_seeds=router.max_seeds, atlas=router.atlas,
        hull=router.hull, clock=router.clock, connection_repair=repair)
