"""Independent review: accepted/deferred prefilter finishes after its slice."""
import json
from types import SimpleNamespace

from luggage_msgs.srv import PrepareJointOperationV2
from test_search_coverage import coverage_case


def run(expire_first):
    request, _, inputs, owner, native = coverage_case(native_cap=6)
    now = [10.]
    owner.clock = owner.planner.clock = lambda: now[0]
    screened, augmented = [], []

    def prefilter(candidate, **kwargs):
        screened.append(dict(candidate=candidate.candidate_id, deadline=kwargs['deadline']))
        if expire_first and len(screened) == 1:
            now[0] = kwargs['deadline'] + .001
        return SimpleNamespace(rejected=False, reason='NO_PROVEN_TARGET_COLLISION',
                               record=lambda: dict(rejected=False))

    owner.planner.endpoints.prefilter = prefilter
    owner.atlas = SimpleNamespace(
        rank_bound=lambda *args: ((0,), dict(reason='NO_SEEDS', branches=0)),
        augment=lambda candidate, **kwargs: (augmented.append(candidate.candidate_id) or candidate, ()))
    result = owner.prepare(request, PrepareJointOperationV2.Response(), inputs,
                           deadline=40., revalidate=lambda *args: True)
    trace = json.loads(result.trace_json)
    completion = next(row[1] for row in trace if row[0] == 'search_completion')
    return dict(expire_first=expire_first, response=result.reason,
        screened=screened, augmented=augmented, actual_endpoint_calls=len(native),
        consumed=completion['consumed'],
        expired=[row for row in trace if len(row)>1 and row[1] == 'CANDIDATE_SLICE_EXPIRED'])


if __name__ == '__main__':
    print(json.dumps(dict(control=run(False), expired=run(True)), indent=2))
