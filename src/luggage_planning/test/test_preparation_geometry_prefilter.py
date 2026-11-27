"""Proven target collisions cannot consume native candidate opportunities."""
import json
from types import SimpleNamespace
import pytest

from luggage_msgs.srv import PrepareJointOperationV2
from test_search_coverage import coverage_case


def test_rejected_bound_targets_never_reach_atlas_or_native_or_spend_credits():
    request, _, inputs, owner, local = coverage_case(native_cap=6)
    inspected, augmented = [], []

    def prefilter(candidate, **kwargs):
        rejected = len(inspected) < 9
        inspected.append((candidate.candidate_id, rejected))
        return SimpleNamespace(rejected=rejected, reason='BOUND_PLACE_TARGET_COLLISION',
            record=lambda: dict(rejected=rejected, native_submitted=False))

    owner.planner.endpoints.prefilter = prefilter
    owner.atlas = SimpleNamespace(
        rank_bound=lambda *args: ((0,), dict(reason='NO_SEEDS', branches=0)),
        augment=lambda candidate, **kwargs: (augmented.append(candidate.candidate_id) or candidate, ()))
    response = owner.prepare(request, PrepareJointOperationV2.Response(), inputs,
                             deadline=40., revalidate=lambda *args: True)
    assert response.reason == 'SEARCH_INCOMPLETE'
    assert len(local) == len(augmented) == 6
    assert not set(name for name, rejected in inspected if rejected) & set(augmented)
    trace = json.loads(response.trace_json)
    assert len([row for row in trace if row[0] == 'candidate_prefilter_rejected']) == 9
    assert len([row for row in trace if row[0] == 'candidate_scheduled']) == 6


@pytest.mark.parametrize('stop', ('slice', 'request', 'cancel'))
def test_prefilter_expiry_or_cancel_spends_no_native_opportunity(stop):
    request, _, inputs, owner, local = coverage_case(native_cap=6)
    now, cancelled = [10.], [False]
    owner.clock = owner.planner.clock = lambda: now[0]
    inspected, augmented = [], []

    def prefilter(candidate, **kwargs):
        inspected.append(candidate.candidate_id)
        if len(inspected) == 1:
            if stop == 'cancel':
                cancelled[0] = True
            else:
                now[0] = (kwargs['deadline'] if stop == 'slice' else 40.) + .001
        return SimpleNamespace(rejected=False)

    owner.planner.endpoints.prefilter = prefilter
    owner.atlas = SimpleNamespace(
        rank_bound=lambda *args: ((0,), dict(reason='NO_SEEDS', branches=0)),
        augment=lambda candidate, **kwargs: (augmented.append(candidate.candidate_id) or candidate, ()))
    response = owner.prepare(request, PrepareJointOperationV2.Response(), inputs,
        deadline=40., cancelled=lambda: cancelled[0], revalidate=lambda *args: True)
    trace = json.loads(response.trace_json)
    completion = next(row[1] for row in trace if row[0] == 'search_completion')
    assert inspected[0] not in augmented
    assert completion['consumed']['native'] == len(local) == len(augmented)
    if stop == 'slice':
        assert len(local) == 6  # Another region can still use all six opportunities.
        assert any(row[:2] == ['candidate_prefilter_deferred', inspected[0]] for row in trace)
    else:
        assert not local
        assert completion['consumed']['slots'] == 0
