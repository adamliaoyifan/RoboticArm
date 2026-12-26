"""Exercise the one-shot held recovery path in local, private ROS services."""
from contextlib import nullcontext
import json
import os
from pathlib import Path

import pytest

from g10_planes.integration.support.audit_held import read
from g10_planes.integration.support.entry_reach import ReachModel
from g10_planes.integration.support.held_scene import WORLD, s20_model
from g10_planes.integration.support.selection import ReleaseScreen
from g10_planes.integration.support.held_trial import prepare_inputs
from g10_planes.integration.support.recorded import recorded
from g10_planes.integration.support.recovery_case import Placement
from g10_planes.integration.support.rest_check import isolated_checks
from luggage_description.placement_rotation import placement_rotation
from luggage_planning.placement_prior.contracts import Transform

ACTIVE = os.getenv('HELD_RUN') == 'recovery'
if ACTIVE:
    from test_joint_operation_endpoints_native import native_stack


@pytest.mark.skipif(not ACTIVE, reason='requires private native services')
@pytest.mark.parametrize('native_stack', [s20_model() if ACTIVE else None], indirect=True, ids=['S20'])
def test_recovery(recorded, native_stack):
    s = native_stack
    rows = {}
    with isolated_checks(s) as native:
        empty, cases = prepare_inputs(native, ['R08'])
        enabled = os.getenv('G7_ENTRY_RECOVERY') == '1'
        model = ReachModel.from_urdf(s.model.urdf) if enabled else None
        for scenario in ('direct', 'shift', 'turn', 'fresh', 'unrelated'):
            task = Placement(native, empty, cases['R08'], scenario, scenario,
                             Path(os.environ['HELD_VIEWS_EXECUTABLE']))
            screen = ReleaseScreen(model, WORLD, task.case.tcp_from_box) if enabled else None
            with screen.catalog(empty, task.case.wdh) if screen else nullcontext():
                row, audit = task.run(prefer_wdh=True)
            if enabled:
                (task.folder/'screen.json').write_text(json.dumps(screen.records))
                assert bool(screen.records) == (scenario in ('direct', 'shift', 'turn'))
            if audit:
                recorded.append(audit)
            rows[scenario] = row
            with (s.directory/'results.jsonl').open('a') as stream:
                stream.write(json.dumps(row, allow_nan=False)+'\n')
            print(scenario, row['reason'], row['scans'], row['attempted'], row['wall_s'], flush=True)
    for name, row in rows.items():
        path = s.directory/name
        scans = int(name in ('fresh','unrelated'))
        assert row['scans'] == scans == int((path/'input/request.txt').is_file())
        assert row['prepare_s'] <= 35 and row['solve_s'] <= 30 and row['scan_s'] <= 20
        assert row['wall_s']-row['prepare_s'] <= 60 and row['attempted'] <= 8
        attempts = read(path/'attempts.json')
        if name in ('direct', 'shift', 'turn'):
            assert len(attempts) == {'direct': 1, 'shift': 2, 'turn': 3}[name]
            assert all(t['motion'] != 'not_evaluated' for t in attempts)
        if name == 'unrelated':
            assert row['reason'] == 'NO_TARGET_GAIN' and row['release_count'] == 0
            assert not row['planned'] and not (path/'feedback.json').exists()
            assert all(t['motion'] == 'not_evaluated' for t in attempts)
            continue
        assert row['complete'] and row['release_count'] == 1 and row['verify_s'] <= 2, row
        target = Transform(**row['target'])
        assert placement_rotation(target.quaternion_xyzw).pose_id == ('DWH' if name == 'turn' else 'WDH')
        if name in ('shift','turn'):
            assert attempts[0]['motion'] == 'refused' and attempts[0]['local'] == 'NO_LOCAL_BRANCH'
            assert attempts[0]['target'] != attempts[-1]['target']
            if name == 'shift':
                assert attempts[0]['target']['quaternion_xyzw'] == attempts[-1]['target']['quaternion_xyzw']
        if name == 'fresh':
            assert read(path/'gap.json')['xyz'] == [39,24,12]
            assert attempts[-1]['generation'] == 1 and attempts[0]['generation'] == 0
