"""Verify observed offline artifacts; no simulated success values or live launch."""
from collections import Counter
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

root = Path(__file__).resolve().parent
files = []


def read(name):
    path = root / name
    files.append(path)
    return json.loads(path.read_text())


def test_ids(name, count):
    path = root / name
    files.append(path)
    cases = list(ET.parse(path).iter('testcase'))
    assert len(cases) == count
    assert not any(c.find(n) is not None for c in cases for n in ('failure', 'error', 'skipped'))
    return [c.attrib['classname'].replace('.', '/') + '.py::' + c.attrib['name'] for c in cases]


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


build = read('build01/manifest.json')
assert build['passed'] and not build['concurrent_changes']
assert build['source_before'] == build['source_after']
install = read('install.json')
assert install['passed'] and len(install['checks']) == 303
assert all(c['passed'] for c in install['checks'])
execution = read('installed01/execution.json')
assert execution['exit_code'] == 0 and not execution['noninstalled_product_imports']
collected = read('installed01/collected.json')
assert Counter(collected) == Counter(test_ids('installed01/tests.xml', 424))
previous_path = root.parent.parent / 'provenance_diagnostic/engineering/installed01/collected.json'
files.append(previous_path)
previous = json.loads(previous_path.read_text())
old = 'scripts/production/test_runtime_metrics.py::test_readiness_requires_actual_paired_renderer_not_system_fallback'
new = 'scripts/production/test_runtime_metrics.py::test_readiness_requires_actual_renderer_and_sensor_not_system_fallback'
assert Counter(collected) == Counter(new if i == old else i for i in previous)
test_ids('checks/native01.xml', 3)
test_ids('native_map02.xml', 3)
assert not read('native_map02_imports.json')['noninstalled']
core = read('native_clock.json')
assert core['passed'] and len(core['controls']) == 3
controls = read('cli_controls02/summary.json')
assert controls['passed'] and len(controls['controls']) == 17
sensor = read('native/verdict.json')
assert sensor['passed'] and len(sensor['controls']) == 9
bundle = root.parent / 'contract/dispatch_bundle.json'
files.append(bundle)
result = dict(passed=True, bundle_sha256=sha(bundle), product_revision=build['revision'],
              reviewer_agent='codex', reviewer_is_implementer=True,
              independent_of_implementation=False, installed_cases=424,
              install_checks=303, native_safety=3, native_owner=3, native_core=3,
              native_sensor_frames=9, official_cli_controls=17,
              files={str(p): sha(p) for p in files}, product='not_evaluated', capacity='not_evaluated')
with (root / 'offline_review.json').open('x') as stream:
    json.dump(result, stream, indent=2)
    stream.write('\n')
print(json.dumps({k: v for k, v in result.items() if k != 'files'}))
