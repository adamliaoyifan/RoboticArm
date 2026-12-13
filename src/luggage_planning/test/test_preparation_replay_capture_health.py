"""A retained certified plan cannot make a partial diagnostic capture complete."""
from preparation_replay_metrics import capture_failures


def test_successful_incumbent_does_not_hide_capture_limit():
    trace=[['incumbent','candidate',[False,10],123.],
           ['search_expansion_refused','RuntimeError','ADMISSION_REPLAY_BUDGET_EXHAUSTED'],
           ['search_finished',124.,'PLAN_READY',14,'SEARCH_EXPANSION_REFUSED']]
    assert capture_failures(trace)==[dict(stage='search_expansion_refused',exception='RuntimeError',reason='ADMISSION_REPLAY_BUDGET_EXHAUSTED')]


def test_solver_or_quota_failure_is_not_a_capture_failure():
    assert capture_failures([['work_result','x','connection','incomplete','STATE_CHECK_CAP'],
        ['search_expansion_refused','RuntimeError','INVALID_GEOMETRY'],
        ['search_finished',124.,'PLAN_READY',14,'SLOTS_CAP']])==[]


def test_complete_success_has_no_capture_failure():
    assert capture_failures([['incumbent','candidate',[],123.],
        ['search_finished',124.,'PLAN_READY',14,'IMPROVEMENT_WINDOW_EXHAUSTED']])==[]
