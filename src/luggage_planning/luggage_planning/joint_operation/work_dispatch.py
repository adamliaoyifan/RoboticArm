"""One scheduled native boundary, with original RPC and result accounting."""
from dataclasses import dataclass

from luggage_planning.joint_operation.planner import certificate_matches
from luggage_planning.joint_operation.search_keys import input_key, attempt_key
from luggage_planning.joint_operation.search_session import WorkOutcome
from luggage_planning.joint_operation.search_types import ResultState
from luggage_planning.joint_operation.shared_search_ports import SharedPhasePort, SharedConnectionPort, failed_backend_outcome


@dataclass(frozen=True)
class DispatchResult:
    value: object
    result_ref: str
    valid: bool
    actual_calls: int


class WorkDispatcher:
    def __init__(self, session):
        self.session = session

    def keys(self, work):
        owner = getattr(work.function, '__self__', None)
        if isinstance(owner, (SharedPhasePort, SharedConnectionPort)):
            return owner.work_keys(*work.args, budget_s=work.budget_s, **work.kwargs)
        options = {key: value for key, value in work.kwargs.items()
                   if key not in ('request_id', 'deadline', 'cancelled')}
        model = getattr(owner, 'model', None)
        validation = tuple(getattr(owner, name, None) for name in (
            'max_samples', 'velocity_limits', 'acceleration_limits', 'release_drop_m'))
        model_validation = tuple(getattr(model, name, None) for name in (
            'model_sha256', 'position_tolerance_m', 'orientation_tolerance_rad'))
        witness = input_key('native-work-v1', self.session.context_key, work.stage,
                            self.session.input_keys.compact(work.args), options, validation, model_validation)
        return witness, attempt_key(witness, budget_s=work.budget_s)

    def cached(self, queued):
        return queued.item.witness_key in self.session.valid

    def run(self, queued, deadline):
        work, session = queued.operation, self.session
        owner = getattr(work.function, '__self__', None)
        before = session.counts['actual_calls']
        if isinstance(owner, SharedPhasePort):
            result = work.run(deadline=deadline, extra_kwargs=dict(attempt_budget_s=work.budget_s,
                prepared_keys=(session.context_key, queued.item.witness_key, queued.item.attempt_key)))
            value = result
        elif isinstance(owner, SharedConnectionPort):
            owner.consumer = queued.item.alternative_ref
            value = work.run(deadline=deadline, extra_kwargs=dict(attempt_budget_s=work.budget_s,
                prepared_keys=(session.context_key, queued.item.witness_key, queued.item.attempt_key)))
            result = owner.last_result
        else:
            request_id = work.kwargs.get('request_id', queued.item.item_id)
            def produce():
                submitted_before = getattr(owner, 'submitted_calls', None)
                try:
                    # Other native ports already own an explicit solver cap.
                    # Certification historically uses all remaining wall time;
                    # the joint scheduler supplies its frozen native allowance.
                    allowance = (dict(query_budget_s=work.budget_s)
                                 if work.stage == 'certification' else None)
                    value = work.run(deadline=deadline, extra_kwargs=allowance)
                except Exception as error:
                    return failed_backend_outcome(owner,submitted_before,request_id,error)
                calls = 1 if submitted_before is None else owner.submitted_calls-submitted_before
                if work.stage == 'certification':
                    valid = certificate_matches(value, *work.args[:2])
                else:
                    valid = (getattr(value, 'valid', getattr(value, 'success', False)) is True
                             and getattr(value, 'complete', False) is True)
                actual_id = getattr(owner, 'last_request_id', '') if calls else ''
                return WorkOutcome(ResultState.VALID if valid else ResultState.INCOMPLETE,
                    value, bool(getattr(value, 'complete', valid)), (), getattr(value, 'reason', 'INVALID_RESPONSE'),
                    (actual_id or request_id,) if calls else (), calls, actual_id)
            result = session.run(work.stage, queued.item.witness_key, queued.item.attempt_key,
                consumer=queued.item.alternative_ref, producer_id=request_id, producer=produce,
                reuse_valid=work.stage != 'certification')
            value = result.payload
        actual_calls = session.counts['actual_calls']-before
        if actual_calls > 1:
            session.invalidate('MULTIPLE_NATIVE_CALLS_IN_ONE_WORK_ITEM')
            raise RuntimeError('MULTIPLE_NATIVE_CALLS_IN_ONE_WORK_ITEM')
        return DispatchResult(value, result.result_id if result is not None else '',
                              result is not None and result.state is ResultState.VALID, actual_calls)
