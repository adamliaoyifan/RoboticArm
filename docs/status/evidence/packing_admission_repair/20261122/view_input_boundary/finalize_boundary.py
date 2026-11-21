#!/usr/bin/env python3
"""Verify the bounded input repair and healthy archived selection, without I/O RPCs."""
import hashlib
import json
from pathlib import Path
import re
import subprocess

ROOT = Path(__file__).resolve().parent
PREVIOUS = ROOT.parent/'view_intent_implementation'


def read(name):
    return json.loads((ROOT/name).read_text())


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    before = (ROOT/'commands/before_camera_boundary/stdout.log').read_text()
    after = (ROOT/'commands/after_camera_boundary/stdout.log').read_text()
    observations = {}
    for name, stream, count, error in [('before', before, 1, 'None'),
                                        ('after', after, 0, 'STARTUP_VIEW_INVALID_INTRINSICS')]:
        # Pytest progress prefixes differ between red and green runs (F / .).
        # Match only the complete JSON observation lines, not traceback text.
        rows = [json.loads(match.group(1)) for line in stream.splitlines()
                if (match := re.fullmatch(r'[.F]*(\{.*\})', line))]
        assert {row['distortion'] for row in rows} == {'nan', 'inf', '-inf'}
        assert len(rows) == 3
        assert all(row['ik_requests'] == row['actions'] == count and row['error'] == error for row in rows)
        observations[name] = rows
    assert read('commands/before_camera_boundary/result.json')['exit'] == 1
    assert read('commands/after_camera_boundary/result.json')['exit'] == 0
    assert '9 passed' in after
    tests = {}
    for name in ('focused_source', 'focused_installed'):
        result = read('commands/'+name+'/result.json')
        assert result['exit'] == 0
        text = (ROOT/'commands'/name/'stdout.log').read_text()
        matched = re.search(r'\b(\d+) passed\b', text)
        assert matched and int(matched[1]) == 174
        tests[name] = int(matched[1])
    build, install = read('build/manifest.json'), read('install_check.json')
    assert build['passed'] and build['exit_code'] == 0 and build['concurrent_changes'] == []
    assert len(build['packages']) == 15 and install['passed'] and len(install['checks']) == 291
    old = json.loads((PREVIOUS/'installed_fixture.json').read_text())
    new = read('installed_fixture.json')
    assert new['installed'] and new['matches_prior_guarded_endpoint']
    assert 0 < new['selection_elapsed_s'] < 10. and new['native_remaining_s'] > 0
    for key in ('inputs', 'source', 'selected', 'hint', 'refinement', 'target_position', 'target_quaternion'):
        assert old[key] == new[key], key
    assert old['detail'] == new['detail']
    assert new['native_calls'] == new['physical_actions'] == new['map_writes'] == 0
    module_parity = {}
    for name, record in new['modules'].items():
        installed = Path(record['path'])
        source = Path('src/luggage_gazebo/luggage_gazebo')/(name+'.py')
        assert 'install-production' in str(installed) and sha(source) == sha(installed) == record['sha256']
        module_parity[name] = record
    # A distorting-input check does not alter the previous native endpoint. Reuse
    # its existing identity proof explicitly; do not present this as a new plan.
    prior_guard = PREVIOUS/'guarded_endpoint_reuse.json'
    assert prior_guard.is_file()
    assert not subprocess.check_output(['git', 'diff', '--',
        'src/luggage_gazebo/luggage_gazebo/startup_view_inputs.py',
        'src/luggage_gazebo/test/test_startup_view_inputs.py',
        'src/luggage_gazebo/test/test_startup_view_intent.py'])
    result = dict(scope='offline startup optical-input boundary; not product acceptance',
        product_revision=build['revision'], tests=tests, distinct_tests=174,
        controls=observations, packages=15, install_checks=291, modules=module_parity,
        unchanged_healthy_selector=True, selected=new['selected'],
        selection_elapsed_s=new['selection_elapsed_s'], native_remaining_s=new['native_remaining_s'],
        prior_guard_identity=dict(path=str(prior_guard), sha256=sha(prior_guard), new_native_calls=0),
        raw_inputs=new['inputs'], original_deadline='2026-11-22T07:55:05+08:00',
        physical_floor_classification='unknown', actual_observation_gain='not_evaluated',
        full_cycle='not_evaluated', original3_new_run='not_evaluated', capacity='not_evaluated',
        full_goal_complete=False, passed=True)
    (ROOT/'summary.json').write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
    print(json.dumps({key: result[key] for key in ('product_revision', 'distinct_tests', 'packages',
        'install_checks', 'unchanged_healthy_selector', 'selection_elapsed_s', 'passed', 'full_goal_complete')}))


if __name__ == '__main__':
    main()
