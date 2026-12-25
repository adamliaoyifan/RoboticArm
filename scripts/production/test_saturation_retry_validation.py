from copy import deepcopy

import pytest
from rclpy.serialization import deserialize_message as decode, serialize_message as encode

from chain_controller import ControllerReplay
from luggage_msgs.srv import ValidateRouteV2 as Route
from test_saturation_controller import journal, save, with_sources
from test_saturation_suffix import native_witness, synthetic_scenes

pytestmark = pytest.mark.usefixtures('synthetic_scenes')


def retry(events, index, *, barrier=False, early=False):
    start = next(i for i, (name, _) in enumerate(events) if name == 'request')
    end = next(i for i, (name, _) in enumerate(events) if name == 'native_suffix_verdict.json')
    attempt = deepcopy(events[(end if early else start):end+1])
    reason = 'CERTIFICATE_OR_SOURCE_NOT_CURRENT' if early else 'CERTIFICATE_OR_SOURCE_CHANGED_DURING_REVALIDATION'
    attempt[-1][1].update(accepted=False, reason=reason, native_validation_id='')
    if barrier:
        attempt.append(('barrier_validation_attempt.json', dict(index=index, attempt=0, accepted=False,
                        reason=reason, retryable_source_change=True)))
        events[end+1:end+1] = [('barrier_validation_attempt.json', dict(index=index, attempt=1, accepted=True,
                                reason='NATIVE_SUFFIX_CHECKED', retryable_source_change=False)),
                               *deepcopy(events[start:end+1])]
    else:
        attempt.append(('strict_motion_outcome.json', dict(index=index, attempt=0, terminal=True, success=False,
                        submitted=False, reason='BOUND_NATIVE_ADMISSION_REQUIRED')))
        events[-1][1]['attempt'] = 1
    return attempt


@pytest.mark.parametrize('barrier', [False, True])
@pytest.mark.parametrize('fault', ['none', 'before_call', 'timeout', 'invalid', 'scene_load', 'collision',
                                   'partial', 'mismatch', 'trajectory', 'missing', 'false_id'])
def test_source_retry_still_requires_original_validation(tmp_path, barrier, fault):
    folder, plan, groups = journal(tmp_path)
    index = 2 if barrier else 3
    events = groups[index]
    attempt = retry(events, index, barrier=barrier, early=fault == 'before_call')
    if fault != 'before_call':
        request = decode(attempt[0][1], Route.Request)
        response = decode(attempt[1][1], Route.Response)
        if fault in ('timeout', 'invalid', 'scene_load'):
            response.result = dict(timeout=3, invalid=1, scene_load=2)[fault]
            response.detail = fault.upper()
        elif fault == 'collision':
            response.leg_results[-1].valid = False
            response.leg_results[-1].reason = 'COLLISION'
        elif fault == 'partial':
            response.leg_results.pop()
        elif fault == 'mismatch':
            response.scene_digest = '0'*64
        elif fault == 'trajectory':
            request.legs[-1].sample_positions_flat[-1] += .01
        elif fault == 'false_id':
            attempt[-2][1]['native_validation_id'] = dict(events)['native_suffix_verdict.json']['native_validation_id']
        attempt[:2] = [] if fault == 'missing' else [('request', encode(request)), ('response', encode(response))]
    events[:0] = attempt
    rows = save(folder, groups)
    replay = ControllerReplay({})
    if fault in ('none', 'before_call'):
        replay.verify(folder, plan, rows)
        assert len(replay.dispatches) == 7
    else:
        with pytest.raises(ValueError, match='CONTROLLER_SUFFIX_'):
            replay.verify(folder, plan, rows)
        assert len(replay.dispatches) == index


def cached_journal(tmp_path):
    folder, plan, groups = journal(tmp_path)
    for i, events in enumerate(groups[:6]):
        witness = native_witness(events, plan.model_sha256, i)
        events.insert(-9, ('native_witness_reuse.json', witness))
    return folder, plan, groups


@pytest.mark.parametrize('reuse', ['call', 'hit', 'coalesced'])
@pytest.mark.parametrize('fault', ['none', 'timeout', 'input', 'index', 'stale', 'extra_call'])
def test_source_retry_binds_original_witness(tmp_path, reuse, fault):
    folder, plan, groups = cached_journal(tmp_path)
    events = groups[3]
    attempt = retry(events, 3)
    response = decode(attempt[1][1], Route.Response)
    if fault == 'timeout':
        response.result = 3
    response.service_time_ns = 123.
    attempt[1] = 'response', encode(response)
    witness = attempt[2][1]
    witness.update(native_witness(attempt, plan.model_sha256, 3), reuse=reuse)
    prefetch = []
    if reuse != 'call':
        prefetch = attempt[:2]
        del attempt[:2]
    if fault == 'input':
        witness['input_sha256'] = '1'*64
    elif fault == 'index':
        witness['next_leg_index'] += 1
    elif fault == 'stale':
        witness['original_validation_id'] = dict(groups[2])['native_suffix_verdict.json']['native_validation_id']
    elif fault == 'extra_call':
        response.result = 3
        attempt[:0] = [events[0], ('response', encode(response))]
    events[:0] = attempt
    groups = [with_sources(events) for events in groups]
    groups[3][:0] = prefetch
    rows = save(folder, groups, sources=False)
    replay = ControllerReplay(dict(operation_pipeline_mode='deduplicated' if reuse == 'call' else 'prefetched'))
    if fault == 'none':
        replay.verify(folder, plan, rows)
        assert len(replay.dispatches) == 7
    else:
        with pytest.raises(ValueError, match='CONTROLLER_SUFFIX_'):
            replay.verify(folder, plan, rows)
        assert len(replay.dispatches) == 3


@pytest.mark.parametrize('origin', ['in_flight', 'prefetch', 'hidden_call', 'pending'])
def test_retry_can_reuse_only_a_completed_witness(tmp_path, origin):
    folder, plan, groups = cached_journal(tmp_path)
    events = groups[3]
    attempt = retry(events, 3, early=origin != 'in_flight')
    pair = events[:2]
    del events[:2]
    events[0][1]['reuse'] = 'hit'
    if origin == 'hidden_call':
        attempt[:0] = pair
    elif origin == 'pending':
        attempt[:0] = pair[:1]
    events[:0] = attempt
    groups = [with_sources(events) for events in groups]
    if origin == 'prefetch':
        groups[3][:0] = pair
    rows = save(folder, groups, sources=False)
    replay = ControllerReplay(dict(operation_pipeline_mode='prefetched'))
    if origin in ('in_flight', 'prefetch'):
        replay.verify(folder, plan, rows)
        assert len(replay.dispatches) == 7
    else:
        with pytest.raises(ValueError, match='CONTROLLER_SUFFIX_(ORDER|INCOMPLETE)'):
            replay.verify(folder, plan, rows)
