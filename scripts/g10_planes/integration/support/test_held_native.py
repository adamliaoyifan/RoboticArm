"""Opt-in. D2's isolated three-service fixture owns the entire ROS lifecycle."""
import json
import os

import pytest

from g10_planes.integration.support.held_route import NativeChecks
from g10_planes.integration.support.held_scene import s20_model
from g10_planes.integration.support.held_trial import prepare_inputs, run_one
from g10_planes.integration.support.workload import AUTO, DIRECTIONS, sizes

# Each negative has a distinct observable failure, state and command count.
NEGATIVE = {
    'no_arrival': ('no_arrival','holding',0),
    'missing_confirmation': ('missing_confirmation','release_unconfirmed',1),
    'late_confirmation': ('late_confirmation','release_unconfirmed',1),
    'missing': ('POST_RELEASE_OBSERVATION_NOT_EVALUATED','released_pending_verification',1),
    'old': ('POST_RELEASE_OBSERVATION_NOT_EVALUATED','released_pending_verification',1),
    'wrong_top': ('POST_RELEASE_TARGET_NOT_OBSERVED','released_pending_verification',1),
    'offset': ('POST_RELEASE_TARGET_NOT_OBSERVED','released_pending_verification',1),
    'occluded': ('POST_RELEASE_TARGET_NOT_OBSERVED','released_pending_verification',1),
    'failed_archive': ('FINALIZE_OWNED_WORLD_REFUSED','released_pending_verification',1),
    'blocked_retreat': ('revalidate_place_retreat_rejected','released_pending_verification',1),
}
MODE = os.getenv('HELD_RUN')
if MODE:
    from test_joint_operation_endpoints_native import native_stack


def requests():
    if MODE == 'matrix':
        names = list(sizes())
        if 'HELD_SHARD' in os.environ:
            shard = int(os.environ['HELD_SHARD'])
            assert 0 <= shard < 5
            names = names[shard::5]
        return [(name, direction, None) for name in names for direction in (*DIRECTIONS, AUTO)]
    if MODE == 'controls':
        return [('carryon', AUTO, fault) for fault in
                (None, *NEGATIVE, 'duplicate_confirmation')]
    if MODE == 'timing':
        return [(name, AUTO, None) for _ in range(6) for name in ('carryon','R08')]
    if MODE == 'smoke':
        return [(name, AUTO, None) for name in ('carryon', 'R08')]
    raise ValueError('UNKNOWN_HELD_RUN')


@pytest.mark.skipif(not MODE, reason='explicit held offline gate')
@pytest.mark.parametrize('native_stack', [s20_model() if MODE else None], indirect=True, ids=['S20'])
def test_held_world(native_stack):
    native = NativeChecks(native_stack)
    workload = requests()
    initial, cases = prepare_inputs(native, sizes())
    results = []
    for number, (name, direction, fault) in enumerate(workload):
        label = f'{number:03}-{name}-{direction[0]}-{direction[1]}'
        result = run_one(native, initial, cases[name], direction, label, fault=fault)
        with (native_stack.directory/'results.jsonl').open('a') as stream:
            stream.write(json.dumps(result, allow_nan=False)+'\n')
        print(label, result['reason'], round(result['wall_s'],3), flush=True)
        results.append(result)

    for result in results:
        assert result['prepare_s'] <= 35 and result['wall_s'] <= 95, result
        if result['planned']:
            assert result['verify_s'] <= 2 and result['wall_s']-result['prepare_s'] <= 60, result
        if result['complete']:
            assert result['planned'] and result['release_count'] == result['retained_count'] == 1
        if result['fault'] in NEGATIVE:
            assert result['planned'] and not result['complete'], result
            actual = result['reason'], result['state'], result['release_count']
            assert actual == NEGATIVE[result['fault']], result
            assert result['retained_count'] == int(result['state']=='released_pending_verification'), result
        elif MODE != 'matrix' or (result['pose'] == 'auto' and result['name'] in ('R08','carryon')):
            assert result['complete'], result
    if MODE == 'matrix':
        assert len(results) == (27 if 'HELD_SHARD' in os.environ else 135)
        for name in {'R08', 'carryon'}.intersection(r['name'] for r in results):
            assert any(row['complete'] and row['name'] == name and row['pose'] in ('WDH','DWH')
                       for row in results), name
