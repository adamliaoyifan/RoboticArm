"""Read retained observations and emit a new reviewer audit, never rewrite them."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

BASE = Path(__file__).resolve().parent.parent


def sha(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1024*1024), b''):
            h.update(block)
    return h.hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--bundle', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    assert not args.output.exists(), 'do not overwrite an audit'
    bundle = json.loads(args.bundle.read_text())
    inputs = {}

    def read(path):
        path = Path(path)
        inputs[str(path)] = sha(path)
        return json.loads(path.read_text())

    def junit(path, expected):
        inputs[str(path)] = sha(path)
        cases = list(ET.parse(path).iter('testcase'))
        assert len(cases) == expected
        assert not any(c.find(tag) is not None for c in cases
                       for tag in ('failure', 'error', 'skipped'))
        return cases

    previous = read(BASE/'dispatch/dispatch_bundle.json')
    for path, digest in previous['protected_files'].items():
        assert sha(path) == digest, ('previous frozen drift', path)
    checked = subprocess.run(bundle['commands']['verify'], capture_output=True, text=True)
    assert checked.returncode == 0, (checked.stdout, checked.stderr)
    regression = BASE/'engineering/g2/installed01'
    expected = read(regression/'collected.json')
    execution = read(regression/'execution.json')
    cases = junit(regression/'tests.xml', 395)
    normalized = []
    for nodeid in expected:
        filename, test_name = nodeid.split('::', 1)
        normalized.append(filename.removesuffix('.py').replace('/', '.')+'::'+test_name)
    actual = [c.attrib['classname']+'::'+c.attrib['name'] for c in cases]
    assert len(set(normalized)) == 395 and actual == normalized
    assert execution['exit_code'] == 0 and not execution['noninstalled_product_imports']
    modules = execution['loaded_product_modules']
    assert len(modules) == 143
    for name, path in modules.items():
        assert str(Path(bundle['workspace'])/'install-production') in path
        assert path in previous['protected_files'], (name, path)
    install = read(BASE/'claude_eval_g2/install.json')
    assert install['passed'] and len(install['checks']) == 300
    assert all(c['passed'] for c in install['checks'])
    junit(BASE/'engineering/g2/checks/native01.xml', 3)
    junit(BASE/'review_role_alignment/native_full_arm02.xml', 2)
    for directory in (BASE/'engineering/g2/native01', BASE/'engineering/g2/native_ik',
                      BASE/'review_role_alignment/native_full_arm02'):
        manifest = read(directory/'manifest.json')
        assert manifest['worker_joined']
        if 'native_exit_code' in manifest:
            assert manifest['native_exit_code'] == 0
        else:
            assert manifest['capture_complete'] and manifest['teardown_exit_codes'] == [0, 0, 0]
            assert [r['kind'] for r in manifest['records']] == ['request', 'response', 'terminal']
        for record in manifest['records']:
            path = directory/record['file']
            inputs[str(path)] = sha(path)
            assert inputs[str(path)] == record['sha256']
    controls = read(BASE/'review_role_alignment/gate_controls01/summary.json')
    assert controls['passed'] and len(controls['controls']) == 17
    for control in controls['controls']:
        result = read(BASE/'review_role_alignment/gate_controls01'/(control['id']+'.json'))
        assert result['exit_code'] == control['expected_exit']
        observed = json.loads(result['stdout'])
        assert observed['passed'] == (control['expected_exit'] == 0)
        if control['reason']:
            assert control['reason'] in observed['reason']
    summary_path = Path(bundle['rehearsal_summary'])
    summary = read(summary_path)
    assert summary['outcome'] == 'STARTUP_READY' and summary['scored_units'] == 0
    identity = read(summary_path.parent/'identity.json')
    for path, digest in identity.items():
        assert sha(path) == digest, ('rehearsal identity drift', path)
    attempt = read(Path(summary['attempts'][-1]['evidence'])/'manifest.json')
    assert attempt['capture_complete'] and not attempt['missing'] and not attempt['residuals_after']
    assert attempt['start_authorized'] is False and attempt['outcome'] == 'STARTUP_READY'
    # Neither cases nor profile paths change. Only output directories change.
    for old, new in zip(previous['cases'], bundle['cases']):
        assert old['id'] == new['id'] and old['box_count'] == new['box_count']
        assert [a.replace(previous['evaluation'], bundle['evaluation']) for a in old['argv']] == new['argv']
    source = BASE/'claude_eval_g2/offline_audit.json'
    inputs[str(source)] = sha(source)
    result = dict(passed=True, bundle_sha256=sha(args.bundle), reviewer_agent='codex',
        reviewer_is_implementer=True, independent_of_implementation=False,
        artifact_hashes=inputs, inspected_not_rerun=dict(installed_cases=395, exact_case_ids=expected,
        product_modules=143, native_safety=3, native_ik=1), new_native_controls=2,
        new_release_cli_controls=17, prior_protected_verified=len(previous['protected_files']),
        rehearsal_identity_verified=len(identity), rehearsal_reused=True,
        product_and_runtime_inputs_unchanged=True,
        original_evaluator_audit=dict(path=str(source), sha256=inputs[str(source)],
            defect='invalid JSON at line 61; retained as received, not silently corrected'),
        full_arm_scope=dict(positive='test_clear_six_leg_route_with_intermediate_arm_collision_body',
            negative='test_intermediate_arm_obstacle_refuses_with_tool_and_payload_clear',
            scope='real native six-leg fixture; intermediate arm3 collision, not deployment qualification'),
        live_product='not_evaluated', independent_implementation_review=False)
    with args.output.open('x') as stream:
        json.dump(result, stream, indent=2)
        stream.write('\n')
    print(json.dumps(dict(passed=True, installed_cases=395, exact_ids=True,
                          new_native_controls=2, gate_controls=17, product_changed=False)))


if __name__ == '__main__':
    main()
