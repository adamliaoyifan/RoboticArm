"""Seven frozen positive worlds. Shards own distinct requests and private DDS domains."""
import json
import os
from pathlib import Path

import pytest

from g10_planes.integration.support.held_scene import s20_model
from g10_planes.integration.support.held_trial import prepare_inputs
from g10_planes.integration.support.recorded import recorded
from g10_planes.integration.support.recovery_case import Placement
from g10_planes.integration.support.rest_check import isolated_checks
from g10_planes.integration.support.workload import AUTO, DIRECTIONS

ACTIVE = os.getenv('HELD_RUN') == 'acceptance'
if ACTIVE:
    from test_joint_operation_endpoints_native import native_stack

WORLDS = dict(direct='carryon',single='standard',cross='carryon',shift='R08',turn='R08',
              fresh='R08',side='carryon')


@pytest.mark.skipif(not ACTIVE, reason='separate isolated acceptance worlds')
@pytest.mark.parametrize('native_stack', [s20_model() if ACTIVE else None], indirect=True, ids=['S20'])
def test_acceptance(recorded, native_stack):
    s = native_stack
    binary = Path(os.environ['HELD_VIEWS_EXECUTABLE'])
    shard = int(os.environ['HELD_SHARD'])
    assert 0 <= shard < len(WORLDS)
    scenario = tuple(WORLDS)[shard]
    box = WORLDS[scenario]
    with isolated_checks(s) as native:
        empty, cases = prepare_inputs(native, [box])
        rows = []
        for direction in (*DIRECTIONS, AUTO):
            label = '-'.join(map(str, (scenario, *direction)))
            trial = Placement(native, empty, cases[box], scenario, label, binary)
            if os.getenv('G7_ENTRY_CAMPAIGN') == '1':
                from g10_planes.integration.support.entry_campaign import screened_trial
                row, audit = screened_trial(trial, direction)
            else:
                row, audit = trial.run(direction)
            if audit:
                recorded.append(audit)
            with (s.directory/'results.jsonl').open('a') as stream:
                stream.write(json.dumps(row, allow_nan=False)+'\n')
            print(label, row['reason'], row['attempted'], round(row['wall_s'],3), flush=True)
            rows.append(row)
            assert row['scans'] == int((trial.folder/'input/request.txt').is_file())
            assert row['scans'] <= int(scenario=='fresh')
            assert row['prepare_s'] <= 35 and row['solve_s'] <= 30 and row['scan_s'] <= 20
            assert row['wall_s']-row['prepare_s'] <= 60 and row['attempted'] <= 8
            if row['planned']:
                assert row['verify_s'] <= 2
            else:
                assert row['release_count'] == 0 and not (trial.folder/'feedback.json').exists()
            if row['complete']:
                assert row['scans'] == int(scenario=='fresh') and row['release_count'] == 1
    completed = [r['pose'] for r in rows if r['complete']]
    if scenario == 'side':
        assert {'WHD','HWD'} <= set(completed)
    if scenario == 'turn':
        assert 'WDH' not in completed and 'DWH' in completed
    if scenario == 'shift':
        assert any(r['pose']=='WDH' and r['complete'] and r['attempted']>1 for r in rows)
    assert 'auto' in completed and set(completed) & {'WDH','DWH'}
