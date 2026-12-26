"""Opt-in optical plate and dual-support trajectory integration."""
import json
import os
from pathlib import Path

import pytest
from g10_planes.elevation.held_views import observe_support
from g10_planes.integration.support.audit_raised import audit_raised
from g10_planes.integration.support.audit_held import check_path, check_release, read
from g10_planes.integration.support.held_trial import save
from g10_planes.integration.support.held_scene import s20_model
from g10_planes.integration.support.held_trial import prepare_inputs
from g10_planes.integration.support.raised_case import PADS, run_raised
from g10_planes.integration.support.raised_controls import check_unknown
from g10_planes.integration.support.rest_check import isolated_checks

ENABLED = os.getenv('HELD_RUN') == 'raised'
if ENABLED:
    from test_joint_operation_endpoints_native import native_stack


@pytest.fixture(scope='module')
def recorded():
    # The outer fixture runs after native_stack has joined and sealed the wire log.
    cases = []
    yield cases
    for stack, row, snapshot, base, report in cases:
        path = stack.directory
        folder = path/row['label']
        manifest = read(path/'manifest.json')
        assert manifest['worker_joined'] and manifest['teardown_exit_codes'] == [0, 0, 0]
        route = read(folder/'path.json')
        check_path(stack.model, read(folder/'initial.json'), row, route)
        check_release(folder, row, route, read(folder/'feedback.json'))
        save(folder/'audit.json', audit_raised(path, row, snapshot, base, report))


@pytest.mark.skipif(not ENABLED, reason='dedicated controlled raised test')
@pytest.mark.parametrize('native_stack', [s20_model() if ENABLED else None], indirect=True, ids=['S20'])
def test_raised(recorded, native_stack):
    s = native_stack
    binary = Path(os.environ['HELD_VIEWS_EXECUTABLE'])
    rows = []
    with isolated_checks(s) as native:
        _, cases = prepare_inputs(native, PADS)
        for name, pads in PADS.items():
            snapshot, heights, frames = observe_support(s.directory/(name+'-input'), binary, pads=pads)
            row, base, report, route = run_raised(native, cases[name], snapshot, heights, frames,
                                          pads, binary, 'raised-'+name)
            if row['complete']:
                recorded.append((s, row, snapshot, base, report))
            if name == 'carryon' and row['complete']:
                check_unknown(native, base, snapshot, heights, pads, route)
            rows.append(row)
            with (s.directory/'results.jsonl').open('a') as stream:
                stream.write(json.dumps(row, allow_nan=False)+'\n')
            print(name, row['reason'], row['support'], row['wall_s'], flush=True)
    for row in rows:
        assert row['planned'] and row['complete'], row
        assert row['catalog_s'] <= 10 and max(row['hot_s']) <= .25
        assert row['verify_s'] <= 2 and row['prepare_s'] <= 35
        assert row['wall_s']-row['prepare_s'] <= 60
        assert row['under_top_unknown'] > 0 and row['release_count'] == 1
