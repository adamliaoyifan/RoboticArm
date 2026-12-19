"""Independent controls for missing data, one slow request and a sustained regression."""
import pytest

from queue_latency import score


def workload():
    return [dict(side=side, round=n, outcome=outcome, index=index, target='placement',
                 frames=index, domain='domain', reason=outcome, segments=segments,
                 receipt_ns=1_000_000, dequeue_to_submit_ns=9_000_000, recapture_ns=6_000_000)
            for side in ('T', 'D2') for n in range(6)
            for outcome, segments in (('VERIFIED', 6), ('FAILED', 0)) for index in range(10)]


def test_missing_or_unpaired():
    rows = workload()
    assert score(rows[:-1])[0] == 'not_evaluated'
    assert score(rows + rows[:1])[0] == 'not_evaluated'
    rows[-1]['domain'] = 'other'
    assert score(rows)[0] == 'not_evaluated'


@pytest.mark.parametrize('metric,limit', [('receipt_ns', 100_000_000),
                                          ('dequeue_to_submit_ns', 3_000_000_000),
                                          ('recapture_ns', 20_000_000_000)])
def test_single_request_cap(metric, limit):
    rows = workload()
    rows[-1][metric] = limit
    assert score(rows)[0] == 'pass'
    rows[-1][metric] += 1
    assert score(rows)[0] == 'fail'
    del rows[-1][metric]
    assert score(rows)[0] == 'not_evaluated'


def test_rejection_ratio_and_warmup():
    rows = workload()
    for r in rows:
        if r['side'] == 'D2' and r['outcome'] == 'FAILED':
            r['receipt_ns'] = 1_100_000 if r['round'] else 200_000_000
    assert score(rows)[0] == 'pass'
    for r in rows:
        if r['side'] == 'D2' and r['outcome'] == 'FAILED' and r['round'] >= 3:
            r['receipt_ns'] += 1
    assert score(rows)[0] == 'fail'
