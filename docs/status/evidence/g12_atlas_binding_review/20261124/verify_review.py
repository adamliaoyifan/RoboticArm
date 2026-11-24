"""Check this review's recorded inputs and historical bindings, without ROS."""
import argparse
import hashlib
import json
from pathlib import Path


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def recorded_hash(manifest, name):
    matches = [line.split('  ', 1)[0] for line in manifest.read_text().splitlines()
               if line.split('  ', 1)[-1] == name]
    if len(matches) != 1:
        raise ValueError(f'expected one manifest entry: {name}')
    return matches[0]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    root = args.root.resolve()
    review = root/'docs/status/evidence/g12_atlas_binding_review/20261124'
    old = root/'docs/status/evidence/g12_static_sync_repair/20261124'
    evaluation = old/'claude_eval'
    audit = json.loads((review/'audit01.json').read_text())
    checks = {'audit_reported_nine_passes': audit['passed'] and
              len(audit['checks']) == 9 and all(audit['checks'].values())}
    for name, expected in audit['inputs'].items():
        checks['audit_input:'+name] = digest(Path(name)) == expected
    trace_path = evaluation/'coverage1/driver/prepare_trace.json'
    trace = json.loads(trace_path.read_text())
    expected_row = ['atlas', 'ATLAS_REFUSED_ONLINE_IK:ValueError:atlas reviewed runtime identity mismatch']
    indices = [i for i, row in enumerate(trace) if row == expected_row]
    checks['actual_prepare_consumer_refusal'] = len(indices) == 1
    checks['historical_report_matches_its_manifest'] = digest(evaluation/'REPORT.md') == recorded_hash(
        evaluation/'manifest.sha256', 'REPORT.md')
    checks['historical_plan_matches_protected_manifest'] = digest(old/'PLAN.md') == recorded_hash(
        old/'protected.sha256', str(old/'PLAN.md'))
    freeze = json.loads((old/'FREEZE.json').read_text())
    for name, expected in freeze['hashes'].items():
        checks['historical_freeze:'+name] = digest(old/name) == expected
    for name in ('audit_binding.py', 'verify_review.py'):
        path = review/name
        compile(path.read_text(), str(path), 'exec')
        checks['python_parses:'+name] = True
    result = {'schema': 'g12-binding-plan-review-verification-v1',
              'passed': all(checks.values()), 'checks': checks,
              'trace_sha256': digest(trace_path), 'actual_consumer_trace_indices': indices,
              'historical_report_sha256': digest(evaluation/'REPORT.md'),
              'scope': 'Recorded local identity checks and historical bindings only; no atlas activation, native replay, product modification or live run.'}
    with args.output.open('x') as stream:
        stream.write(json.dumps(result, indent=2)+'\n')
    print(json.dumps({'passed': result['passed'], 'checks': len(checks),
                      'actual_consumer_trace_indices': indices}))
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
