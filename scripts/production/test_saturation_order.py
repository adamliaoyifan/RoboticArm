from copy import deepcopy
from hashlib import sha256

import pytest
from rclpy.serialization import deserialize_message

from chain_controller import ControllerReplay
from luggage_msgs.srv import ValidateRouteV2
from luggage_planning.joint_operation.native_witness_cache import geometric_request_key
from test_saturation_controller import journal, refresh, save, with_sources
from test_saturation_suffix import synthetic_scenes

pytestmark = pytest.mark.usefixtures('synthetic_scenes')


def capture(folder, groups, *, sources=True):
    groups = [with_sources(events) if sources or i < 6 else events for i, events in enumerate(groups)]
    rows = save(folder, groups, sources=False)
    offset = 0
    for events in groups:
        index = next(i for i, (name, _) in enumerate(events) if name == 'motion_dispatch.json')
        sent = events[index][1]['monotonic_ns']
        for i in range(len(events)):
            start = sent + (i-index)*10
            rows[offset+i].update(monotonic_ns=start, written_monotonic_ns=start+1)
        offset += len(events)
    return rows


@pytest.mark.parametrize('view', [False, True])
@pytest.mark.parametrize('after', ['goal', 'admission', 'dispatch', 'terminal', 'decision_only'])
def test_native_decision_cannot_follow_goal_even_with_increasing_times(tmp_path, view, after):
    folder, plan, groups = journal(tmp_path, view)
    events = groups[-1]
    count = 2 if view else 3
    if after == 'decision_only':
        count = 1
    moved = events[-8-count:-8]
    del events[-8-count:-8]
    insert = {'goal': -7, 'admission': -6, 'dispatch': -4, 'terminal': -2, 'decision_only': -2}[after]
    events[insert:insert] = moved
    rows = capture(folder, groups)
    assert all(a['written_monotonic_ns'] < b['monotonic_ns'] for a, b in zip(rows, rows[1:]))
    with pytest.raises(ValueError, match='CONTROLLER_SUFFIX_ORDER'):
        ControllerReplay({}).verify(folder, plan, rows)


@pytest.mark.parametrize('view', [False, True])
@pytest.mark.parametrize('fault', ['none', 'request', 'decision', 'write', 'sent', 'outcome'])
def test_native_decision_must_finish_before_admission_and_send(tmp_path, view, fault):
    folder, plan, groups = journal(tmp_path, view)
    if fault == 'sent':
        groups[-1][-5][1]['monotonic_ns'] -= 100
    rows = capture(folder, groups)
    request = max(i for i, row in enumerate(rows)
                  if row['file'][6:-3] == ('explore_native_request' if view else 'request'))
    decision = max(i for i, row in enumerate(rows)
                   if row['file'][6:-3] == ('explore_native_response' if view else 'native_suffix_verdict.json'))
    if fault == 'sent':
        for row in rows[-len(groups[-1]):]:
            row['monotonic_ns'] += 100
            row['written_monotonic_ns'] += 100
    elif fault == 'request':
        rows[request]['written_monotonic_ns'] = rows[request+1]['monotonic_ns'] + 1
    elif fault == 'decision':
        rows[decision].update(monotonic_ns=rows[-3]['monotonic_ns'], written_monotonic_ns=rows[-3]['written_monotonic_ns'])
    elif fault == 'write':
        rows[decision]['written_monotonic_ns'] = rows[decision+1]['monotonic_ns']
    elif fault == 'outcome':
        rows[-1]['monotonic_ns'] = rows[-3]['monotonic_ns']
    if fault == 'none':
        ControllerReplay({}).verify(folder, plan, rows)
    else:
        with pytest.raises(ValueError, match='CONTROLLER_SUFFIX_ORDER|CONTROLLER_DISPATCH'):
            ControllerReplay({}).verify(folder, plan, rows)


@pytest.mark.parametrize('fault', ['none', 'barrier_only', 'wrong_index', 'misplaced', 'late_write'])
def test_barrier_validation_does_not_admit_a_leg(tmp_path, fault):
    folder, plan, groups = journal(tmp_path, False)
    events = groups[2]
    attempt = dict(index=2, attempt=0, accepted=True, reason='NATIVE_SUFFIX_CHECKED', retryable_source_change=False)
    barrier = deepcopy(events[-11:-8]) + [('barrier_validation_attempt.json', attempt)]
    if fault == 'barrier_only':
        del events[-11:-8]
    elif fault == 'wrong_index':
        attempt['index'] = 1
    if fault == 'misplaced':
        events[-2:-2] = barrier
    else:
        events[1:1] = barrier
    rows = capture(folder, groups)
    if fault == 'late_write':
        index = [i for i, row in enumerate(rows) if 'barrier_validation_attempt' in row['file']][1]
        rows[index]['written_monotonic_ns'] = rows[index+1]['monotonic_ns'] + 1
    if fault == 'none':
        ControllerReplay({}).verify(folder, plan, rows)
    else:
        with pytest.raises(ValueError, match='CONTROLLER_'):
            ControllerReplay({}).verify(folder, plan, rows)


@pytest.mark.parametrize('prior_records', [0, 1, 2, 3])
def test_unsubmitted_retry_cannot_inherit_partial_or_complete_validation(tmp_path, prior_records):
    folder, plan, groups = journal(tmp_path, False)
    events = groups[1]
    events[-1][1]['attempt'] = 1
    retry = dict(index=1, attempt=0, success=False, submitted=False, terminal=True, reason='CURRENT_SOURCE_REFUSED')
    events.insert(prior_records, ('strict_motion_outcome.json', retry))
    rows = capture(folder, groups)
    if prior_records:
        with pytest.raises(ValueError, match='CONTROLLER_SUFFIX_ORDER'):
            ControllerReplay({}).verify(folder, plan, rows)
    else:
        ControllerReplay({}).verify(folder, plan, rows)


@pytest.mark.parametrize('fresh', [False, True])
def test_explore_retry_needs_another_decision(tmp_path, fresh):
    folder, plan, groups = journal(tmp_path)
    events = groups[-1]
    events[-1][1]['attempt'] = 1
    retry = ('explore_motion_outcome.json', dict(attempt=0, success=False, submitted=False,
                                                 terminal=True, reason='CURRENT_SOURCE_REFUSED'))
    events[3:3] = [retry, *refresh()] + (events[1:3] if fresh else [])
    rows = capture(folder, groups)
    if fresh:
        ControllerReplay({}).verify(folder, plan, rows)
    else:
        with pytest.raises(ValueError, match='CONTROLLER_VIEW_CERTIFICATE'):
            ControllerReplay({}).verify(folder, plan, rows)


@pytest.mark.parametrize('reason', ['CURRENT_SOURCE_REFUSED', 'CURRENT_SOURCE_CHANGED'])
@pytest.mark.parametrize('case', ['new_attempt', 'absent', 'no_timing', 'no_scene', 'duplicate',
                                  'reverse', 'after_new_request', 'after_goal', 'wrong_attempt',
                                  'rerank', 'rerank_before_refresh', 'rerank_wrong_attempt', 'rerank_same_view'])
def test_source_retry_cannot_cross_proposal_or_capture(tmp_path, case, reason):
    folder, plan, groups = journal(tmp_path)
    events = groups[-1]
    retry = ('explore_motion_outcome.json', dict(attempt=0, success=False, submitted=False,
                                                 terminal=True, reason=reason))
    first = deepcopy(events[1:5 if reason == 'CURRENT_SOURCE_CHANGED' else 3])
    change = refresh()
    events[-1][1]['attempt'] = 1
    if case == 'absent':
        change.clear()
    elif case == 'no_timing':
        change.pop(0)
    elif case == 'no_scene':
        change.pop()
    elif case == 'duplicate':
        change.append(change[-1])
    elif case == 'reverse':
        change.reverse()
    elif case in ('after_new_request', 'after_goal'):
        at = 3 if case == 'after_new_request' else 4
        events[at:at] = change
        change = []
    elif case == 'wrong_attempt':
        events[-1][1]['attempt'] = 0
    elif case.startswith('rerank'):
        if case == 'rerank_before_refresh':
            change.clear()
        if case != 'rerank_same_view':
            events[0][1]['view'] = 'abandoned'
        change.extend([('explore_candidate_refused.json', dict(reason='CLEARANCE_REFUSED')),
                       ('explore_proposal.json', dict(view='view'))])
        events[-1][1]['attempt'] = int(case == 'rerank_wrong_attempt')
    events[1:1] = [*first, retry, *change]
    rows = capture(folder, groups)
    controller = ControllerReplay({})
    if case in ('new_attempt', 'rerank'):
        controller.verify(folder, plan, rows)
        assert len(controller.dispatches) == 7
    else:
        with pytest.raises(ValueError, match='CONTROLLER_'):
            controller.verify(folder, plan, rows)


def source(equal):
    verdict = dict(policy='lifecycle_and_world', source_admitted=True, world_equal=equal,
                   checked_revision=1, current_revision=2)
    return 'current_source_verdict.json', verdict


@pytest.mark.parametrize('renew', ['full', 'none', 'late_response', 'old_decision', 'no_marker',
                                   'marker_only', 'marker_refresh', 'overwritten', 'rerank', 'premature_rerank',
                                   'unchanged', 'changed_twice', 'changed_then_current', 'not_admitted'])
def test_optimizer_source_change_invalidates_earlier_trials(tmp_path, renew):
    folder, plan, groups = journal(tmp_path)
    events = groups[-1]
    marker = ('explore_postprocess.json', dict(reason='INPUT_INVALID_OR_STOPPED', adopted=False))
    changed = [source(False), marker]
    if renew == 'no_marker':
        changed.pop()
    elif renew in ('marker_only', 'marker_refresh'):
        changed.pop(0)
    elif renew == 'overwritten':
        changed[1:] = [source(True), ('explore_postprocess.json', dict(reason='NO_NET_GAIN', adopted=False))]
    elif renew == 'unchanged':
        changed[0] = source(True)
    elif renew in ('changed_twice', 'changed_then_current'):
        changed.insert(1, source(renew == 'changed_then_current'))
    elif renew == 'not_admitted':
        changed[0][1]['source_admitted'] = False
    retry = renew in ('full', 'rerank', 'marker_refresh', 'unchanged', 'changed_twice',
                      'changed_then_current', 'not_admitted')
    if retry or renew in ('late_response', 'old_decision'):
        changed.extend(refresh())
        events[-1][1]['attempt'] = 1
    if renew in ('rerank', 'premature_rerank'):
        events[0][1]['view'] = 'abandoned'
        changed.extend([('explore_candidate_refused.json', dict(reason='EXPLORATION_CLEARANCE_REFUSED')),
                        ('explore_proposal.json', dict(view='view'))])
        events[-1][1]['attempt'] = 0
    if retry or renew == 'premature_rerank':
        changed.extend(events[1:3])
    position = 2 if renew == 'late_response' else 3
    events[position:position] = changed
    rows = capture(folder, groups)
    controller = ControllerReplay({})
    if renew in ('full', 'rerank', 'changed_twice'):
        controller.verify(folder, plan, rows)
        assert len(controller.dispatches) == 7
    else:
        with pytest.raises(ValueError, match='CONTROLLER_'):
            controller.verify(folder, plan, rows)
        assert len(controller.dispatches) == 6


@pytest.mark.parametrize('gate', ['goal', 'dispatch'])
@pytest.mark.parametrize('fault', ['none', 'absent', 'world', 'source', 'truthy', 'policy', 'backward',
                                   'late', 'overwrite', 'mistimed'])
def test_each_view_source_check_must_authorize_its_own_gate(tmp_path, gate, fault):
    folder, plan, groups = journal(tmp_path)
    events = groups[-1] = with_sources(groups[-1])
    first, second = [i for i, (name, _) in enumerate(events) if name == 'current_source_verdict.json']
    i = first if gate == 'goal' else second
    verdict = events[i][1]
    events[first][1]['current_revision'] = 2
    events[second][1]['current_revision'] = 3
    if fault == 'absent':
        del events[i]
    elif fault == 'world':
        verdict['world_equal'] = False
    elif fault == 'source':
        verdict['source_admitted'] = False
    elif fault == 'truthy':
        verdict['world_equal'] = 1
    elif fault == 'policy':
        verdict['policy'] = 'other'
    elif fault == 'backward':
        verdict['current_revision'] = 0
    elif fault == 'late':
        events[i+1], events[i] = events[i], events[i+1]
    elif fault == 'overwrite':
        events.insert(i, source(False))
    rows = capture(folder, groups, sources=False)
    if fault == 'mistimed':
        index = len(rows)-len(events)+i
        rows[index]['written_monotonic_ns'] = rows[index+1]['monotonic_ns']
    controller = ControllerReplay({})
    if fault == 'none':
        controller.verify(folder, plan, rows)
        assert len(controller.dispatches) == 7
    else:
        with pytest.raises(ValueError, match='CONTROLLER_'):
            controller.verify(folder, plan, rows)
        assert len(controller.dispatches) == 6


@pytest.mark.parametrize('reason', ['CURRENT_SOURCE_REFUSED', 'CURRENT_SOURCE_CHANGED'])
@pytest.mark.parametrize('fault', ['absent', 'positive', 'nonretryable', 'old_revision', 'stale_check'])
def test_retry_requires_a_retryable_source_change_and_new_checks(tmp_path, fault, reason):
    folder, plan, groups = journal(tmp_path)
    events = groups[-1]
    retry = ('explore_motion_outcome.json', dict(attempt=0, success=False, submitted=False,
                                                 terminal=True, reason=reason))
    first = events[1:5 if reason == 'CURRENT_SOURCE_CHANGED' else 3]
    events[1:1] = [*first, retry, *refresh()]
    events[-1][1]['attempt'] = 1
    events = groups[-1] = with_sources(events)
    refused = events.index(retry)-1
    final_check = max(i for i, (name, _) in enumerate(events) if name == 'current_source_verdict.json')
    if fault == 'absent':
        del events[refused]
    elif fault == 'positive':
        events[refused] = source(True)
    elif fault == 'nonretryable':
        events[refused][1]['source_admitted'] = False
    elif fault == 'old_revision':
        events[final_check] = source(True)
    elif fault == 'stale_check':
        events.insert(refused+1, events.pop(final_check))
    with pytest.raises(ValueError, match='CONTROLLER_'):
        ControllerReplay({}).verify(folder, plan, capture(folder, groups, sources=False))


@pytest.mark.parametrize('case', ['fallback', 'unclosed', 'no_goal_check', 'no_dispatch_check', 'stale',
                                  'orphan', 'adopted_invalid'])
def test_optimizer_checks_are_not_motion_authorization(tmp_path, case):
    folder, plan, groups = journal(tmp_path)
    events = groups[-1] = with_sources(groups[-1])
    if case == 'no_goal_check':
        del events[3]
    if case == 'no_dispatch_check':
        del events[6]
    optimizer = [source(True), ('explore_postprocess_input_config.txt', b'worker'), source(case != 'stale')]
    if case != 'unclosed':
        optimizer.append(('explore_postprocess.json', dict(reason='CERTIFICATION_DEADLINE', adopted=False)))
    if case == 'orphan':
        events.append(source(False))
    if case == 'adopted_invalid':
        optimizer[-1][1].update(reason='INPUT_INVALID_OR_STOPPED', adopted=True)
    events[3:3] = optimizer
    rows = capture(folder, groups, sources=False)
    if case == 'fallback':
        ControllerReplay({}).verify(folder, plan, rows)
    else:
        with pytest.raises(ValueError, match='CONTROLLER_'):
            ControllerReplay({}).verify(folder, plan, rows)


@pytest.mark.parametrize('reuse', ['hit', 'coalesced'])
@pytest.mark.parametrize('fault', ['none', 'early_call', 'late_pair', 'late_witness', 'late_verdict'])
def test_prefetch_can_overlap_prior_motion_but_never_authorizes_motion(tmp_path, reuse, fault):
    folder, plan, groups = journal(tmp_path, False)
    for index, events in enumerate(groups):
        request = deserialize_message(dict(events)['request'], ValidateRouteV2.Request)
        key = geometric_request_key(request, plan.model_sha256)
        verdict = dict(events)['native_suffix_verdict.json']
        witness = dict(reuse=reuse if index == 1 else 'call', next_leg_index=index, execution_authorized=False,
                       original_validation_id=verdict['native_validation_id'], input_sha256=sha256(key).hexdigest())
        events.insert(-9, ('native_witness_reuse.json', witness))
    first, second = groups[:2]
    request, response = second[:2]
    del second[:2]
    prefetch = dict(index=1, reuse='call', execution_authorized=False,
                    original_validation_id=second[0][1]['original_validation_id'])
    first.insert(-4 if fault == 'early_call' else -3, request)
    if fault == 'late_pair':
        second.insert(1, response)
    else:
        first[-2:-2] = [response, ('suffix_prefetch.json', prefetch)]
    if fault == 'late_witness':
        second.insert(-2, second.pop(0))
    if fault == 'late_verdict':
        second.insert(-2, second.pop(1))
    rows = capture(folder, groups)
    if fault == 'none':
        response_index = next(i for i, row in enumerate(rows) if 'suffix_prefetch.json' in row['file'])-1
        assert rows[response_index]['file'].endswith('_response.gz')
        rows[response_index]['monotonic_ns'] = rows[response_index-1]['monotonic_ns'] - 1
        ControllerReplay(dict(operation_pipeline_mode='prefetched')).verify(folder, plan, rows)
    else:
        with pytest.raises(ValueError, match='CONTROLLER_SUFFIX'):
            ControllerReplay(dict(operation_pipeline_mode='prefetched')).verify(folder, plan, rows)
