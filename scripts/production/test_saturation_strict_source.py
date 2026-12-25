from copy import deepcopy

import pytest

from chain_controller import ControllerReplay
from test_saturation_controller import journal, save, with_sources
from test_saturation_suffix import synthetic_scenes

pytestmark = pytest.mark.usefixtures('synthetic_scenes')


def strict_journal(root):
    folder, plan, groups = journal(root, False)
    return folder, plan, [with_sources(events) for events in groups]


def checks(events):
    return [i for i, (name, _) in enumerate(events) if name == 'current_source_verdict.json']


def verify(folder, plan, groups, *, rejected=False):
    controller = ControllerReplay({})
    rows = save(folder, groups, sources=False)
    if rejected:
        with pytest.raises(ValueError, match='CONTROLLER_'):
            controller.verify(folder, plan, rows)
    else:
        controller.verify(folder, plan, rows)
        assert len(controller.dispatches) == 6


@pytest.mark.parametrize('leg', range(6))
@pytest.mark.parametrize('position', range(4))
@pytest.mark.parametrize('fault', ['absent', 'rejected'])
def test_each_strict_source_check_is_required(tmp_path, leg, position, fault):
    folder, plan, groups = strict_journal(tmp_path)
    events = groups[leg]
    i = checks(events)[-4:][position]
    if fault == 'absent':
        events.pop(i)
    else:
        events[i][1]['world_equal'] = False
    verify(folder, plan, groups, rejected=True)


@pytest.mark.parametrize('leg', [0, 2, 5])
@pytest.mark.parametrize('fault', ['no_barrier', 'missing_first', 'missing_last', 'changed_first', 'changed_last'])
def test_barrier_sources_cannot_be_supplied_by_the_leg(tmp_path, leg, fault):
    folder, plan, groups = strict_journal(tmp_path)
    events = groups[leg]
    if fault == 'no_barrier':
        end = next(i for i, (name, _) in enumerate(events) if name == 'barrier_validation_attempt.json')
        del events[int(leg == 0):end+1]
    else:
        i = checks(events)[int(fault.endswith('last'))]
        if fault.startswith('missing'):
            events.pop(i)
        else:
            events[i][1]['world_equal'] = False
    verify(folder, plan, groups, rejected=True)


@pytest.mark.parametrize('fault', ['none', 'policy', 'truthy', 'wrong_capture', 'backwards', 'nonretryable',
                                   'duplicate', 'overwritten', 'before_response', 'after_measure', 'before_goal',
                                   'before_admission'])
def test_source_verdict_must_match_its_checked_scene_and_phase(tmp_path, fault):
    folder, plan, groups = strict_journal(tmp_path)
    events = groups[3]
    _, _, post, final = checks(events)
    verdict = events[final][1]
    verdict['current_revision'] += 1
    if fault == 'policy':
        verdict['policy'] = 'other'
    elif fault == 'truthy':
        verdict['world_equal'] = 1
    elif fault == 'wrong_capture':
        verdict['checked_revision'] -= 1
    elif fault == 'backwards':
        verdict['current_revision'] = 6
    elif fault == 'nonretryable':
        verdict['source_admitted'] = False
    elif fault in ('duplicate', 'overwritten'):
        events.insert(final, deepcopy(events[final]))
        events[final][1]['world_equal'] = fault == 'duplicate'
    elif fault == 'before_response':
        events.insert(post-1, events.pop(post))
    elif fault == 'after_measure':
        events.insert(final+1, events.pop(final))
    elif fault == 'before_goal':
        events.insert(final-2, events.pop(final))
    elif fault == 'before_admission':
        events.insert(final-1, events.pop(final))
    verify(folder, plan, groups, rejected=fault != 'none')


@pytest.mark.parametrize('reason', ['CURRENT_SOURCE_REFUSED', 'CERTIFICATE_OR_SOURCE_NOT_CURRENT',
                                    'CERTIFICATE_OR_SOURCE_CHANGED_DURING_REVALIDATION', 'CURRENT_SOURCE_CHANGED'])
@pytest.mark.parametrize('fault', ['none', 'missing_refresh', 'positive', 'nonretryable', 'wrong_reason'])
def test_retry_requires_matching_negative_and_recapture(tmp_path, reason, fault):
    folder, plan, groups = journal(tmp_path, False)
    events = groups[3]
    retry = deepcopy(events[:5])
    if reason == 'CURRENT_SOURCE_REFUSED':
        retry.clear()
    elif reason.startswith('CERTIFICATE_'):
        retry = retry[:3] if reason.endswith('REVALIDATION') else retry[2:3]
        retry[-1][1].update(accepted=False, reason=reason, native_validation_id='')
        reason = 'BOUND_NATIVE_ADMISSION_REQUIRED'
    retry.append(('strict_motion_outcome.json', dict(index=3, attempt=0, terminal=True, success=False,
                                                    submitted=False, reason=reason)))
    events[-1][1]['attempt'] = 1
    events[:0] = retry
    groups = [with_sources(group) for group in groups]
    events = groups[3]
    outcome = next(i for i, (name, _) in enumerate(events) if name == 'strict_motion_outcome.json')
    negative = events[max(i for i in checks(events) if i < outcome)][1]
    assert negative['world_equal'] is False
    if fault == 'missing_refresh':
        assert events.pop(outcome+1)[0] == 'execution_capture_timing.json'
    elif fault == 'positive':
        negative['world_equal'] = True
    elif fault == 'nonretryable':
        negative['source_admitted'] = False
    elif fault == 'wrong_reason':
        events[outcome][1]['reason'] = ('CURRENT_SOURCE_REFUSED' if reason != 'CURRENT_SOURCE_REFUSED'
                                        else 'BOUND_NATIVE_ADMISSION_REQUIRED')
    verify(folder, plan, groups, rejected=fault != 'none')


@pytest.mark.parametrize('late', [False, True])
@pytest.mark.parametrize('fault', ['none', 'attempt', 'not_retryable', 'missing_refresh', 'positive', 'wrong_reason'])
def test_barrier_retry_has_its_own_fresh_validation(tmp_path, late, fault):
    folder, plan, groups = strict_journal(tmp_path)
    events = groups[2]
    end = next(i for i, (name, _) in enumerate(events) if name == 'barrier_validation_attempt.json')
    retry = deepcopy(events[:end+1])
    reason = 'CERTIFICATE_OR_SOURCE_CHANGED_DURING_REVALIDATION' if late else 'CERTIFICATE_OR_SOURCE_NOT_CURRENT'
    if not late:
        del retry[2:-2]
    retry[checks(retry)[-1]][1]['world_equal'] = fault == 'positive'
    retry[-2][1].update(accepted=False, reason=reason, native_validation_id='')
    retry[-1][1].update(accepted=False, reason=reason, retryable_source_change=fault != 'not_retryable')
    if fault == 'wrong_reason':
        retry[-1][1]['reason'] = 'NATIVE_SUFFIX_CHECKED'
    events[end][1]['attempt'] = 0 if fault == 'attempt' else 1
    if fault == 'missing_refresh':
        events.pop(0)
    events[:0] = retry
    verify(folder, plan, groups, rejected=fault != 'none')
