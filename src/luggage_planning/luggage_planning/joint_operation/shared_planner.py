"""Serial candidate ordering with request-local phase/connection sharing."""
from dataclasses import replace

from luggage_planning.joint_operation.planner import JointOperationPlanner
from luggage_planning.joint_operation.search_session import SearchSession
from luggage_planning.joint_operation.search_types import CertifiedIncumbent, ResultState
from luggage_planning.joint_operation.shared_search_ports import (
    SharedPhasePort, SharedConnectionPort, intern_candidate, shared_aperture_router,
)


class SharedOperationPlanner(JointOperationPlanner):
    search_mode = 'shared'

    def __init__(self, *args, phase_port, session_max_bytes=1024*1024*1024, content_reuse=False, identity_reuse=False, **kwargs):
        super().__init__(*args, **kwargs)
        self.content_reuse = content_reuse
        self.identity_reuse = identity_reuse
        self.phase_port, self.session_max_bytes = phase_port, session_max_bytes

    def prepare(self, identity, start_joints, candidates, *, search_context, **kwargs):
        began = self.clock()
        if identity != search_context.identity or tuple(start_joints) != search_context.start_joints:
            raise ValueError('SEARCH_CONTEXT_OPERATION_MISMATCH')
        cancelled = kwargs.get('cancelled', lambda: False)
        session = SearchSession(search_context, max_bytes=self.session_max_bytes,
                                clock=self.clock, cancelled=cancelled, content_reuse=self.content_reuse, identity_reuse=self.identity_reuse)
        phases, connections = SharedPhasePort(session, self.phase_port), SharedConnectionPort(session, self.connections)
        planner = JointOperationPlanner(phases, connections, self.certification,
            velocity_scale=self.velocity_scale, acceleration_scale=self.acceleration_scale,
            certification_reserve_s=self.reserve_s, max_candidates=self.max_candidates,
            max_branch_attempts=self.max_branch_attempts,
            max_branch_attempts_per_candidate=self.candidate_branch_cap,
            aperture_router=shared_aperture_router(self.aperture_router, connections),
            path_cache=self.path_cache, branch_search=self.branch_search, clock=self.clock)
        def admitted():
            iterator = iter(candidates)
            try:
                for candidate in iterator:
                    if not session._live() or session.resource_reason:
                        return
                    connections.consumer = candidate.candidate_id
                    yield intern_candidate(session, candidate)
            finally:
                close = getattr(iterator, 'close', None)
                if close is not None: close()
        def retain(plan, candidate, score):
            references = phases.references.get(candidate.candidate_id, set()) | connections.references.get(candidate.candidate_id, set())
            dependencies = tuple(sorted(ref for ref in references if ref in session.results
                and session.results[ref].state is ResultState.VALID))
            session.retain_incumbent(CertifiedIncumbent(plan,
                (plan.identity, plan.certificate_id), tuple(score or ()),
                (plan.certificate_id,), dependencies))
        try:
            result = planner.prepare(identity, start_joints, admitted(), on_incumbent=retain, **kwargs)
            report = session.record()
            if not session._live():
                result = replace(result, status='CANCELLED' if cancelled() else 'SEARCH_INCOMPLETE',
                                 plan=None, candidate=None)
            return replace(result, trace=(*result.trace, *session.trace, ('search_session', report)),
                           elapsed_s=max(0., self.clock()-began))
        finally:
            session.finish()
