"""Distinguish exhaustion of local branches from native time or evidence limits."""
import pytest

from g10_planes.integration.support.audit_outcomes import outcome


HELD = dict(reason='CANDIDATES_EXHAUSTED', planned=False, complete=False, release_count=0)
NONE = dict(motion='refused', local='NO_LOCAL_BRANCH', outcomes=[])


@pytest.mark.parametrize('step,reason,stages', [
    (NONE, 'no_local_branch_in_shortlist', ()),
    (dict(NONE, local='DEADLINE'), 'native_deadline', ('local',)),
    (dict(NONE, local='BRANCH_LIMIT', outcomes=[dict(reason='OPERATION_CANCELLED_OR_DEADLINE'),
        dict(edges=[dict(reason='DEADLINE')])]), 'native_deadline', ('certification','connection')),
    (dict(motion='not_evaluated'), 'no_admitted_candidate', ()),
])
def test_report(step,reason,stages):
    assert outcome(HELD, [step]) == (reason, stages)
    done = dict(HELD, planned=True, complete=True, release_count=1)
    assert outcome(done, [step]) == ('complete', ())


def test_revalidation_is_a_separate_gate():
    stopped = dict(HELD, reason='revalidate_carry_rejected', planned=True)
    assert outcome(stopped, [NONE]) == ('revalidate_carry_rejected', ())
    with pytest.raises(ValueError, match='UNPLANNED_RELEASE'):
        outcome(dict(HELD, release_count=1), [NONE])
