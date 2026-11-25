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
execution = read('installed02/execution.json')
assert execution['exit_code'] == 0 and not execution['noninstalled_product_imports']
collected = read('installed02/collected.json')
assert Counter(collected) == Counter(test_ids('installed02/tests.xml', 429))
previous_path = root.parent.parent / 'precision_generation/engineering/installed01/collected.json'
files.append(previous_path)
previous = json.loads(previous_path.read_text())
new_ids = [
    'src/luggage_planning/test/test_joint_operation_planner.py::test_scored_candidate_keeps_certification_reserve_after_search_slice[' + result + ']'
    for result in ('valid', 'refused', 'late')]
new_ids += [
    'src/luggage_planning/test/test_joint_operation_planner.py::test_scored_candidate_certification_reserve_never_extends_request_deadline',
    'src/luggage_planning/test/test_joint_operation_planner.py::test_scored_candidate_late_geometry_cannot_use_certification_reserve']
assert Counter(collected) == Counter(previous + new_ids)
test_ids('checks/native01.xml', 3)
test_ids('native_map02.xml', 3)
assert not read('native_map02_imports.json')['noninstalled']
core = read('native_clock.json')
assert core['passed'] and len(core['controls']) == 3
controls = read('cli_controls/summary.json')
assert controls['passed'] and len(controls['controls']) == 17
sensor = read('native/verdict.json')
assert sensor['passed'] and len(sensor['controls']) == 9
witness_root = root.parent.parent / 'precision_generation/failure_review'
witness = read(witness_root / 'native_cert01/verdict.json')
assert witness['passed'] and len(witness['cases']) == 3
witness_identity = read(witness_root / 'native_cert01/identity.json')
assert all(sha(Path(p)) == digest for p, digest in witness_identity.items())
files.extend(Path(p) for p in witness_identity)
prior_build = read(root.parent.parent / 'precision_generation/engineering/build01/manifest.json')
native_sources = {p: digest for p, digest in build['source_after'].items()
                  if p.startswith('src/luggage_planning/') and
                  (Path(p).suffix in ('.cpp', '.hpp', '.h') or p.endswith('CMakeLists.txt'))}
assert native_sources and all(prior_build['source_after'].get(p) == digest
                             for p, digest in native_sources.items())
bundle = root.parent / 'contract/dispatch_bundle.json'
files.append(bundle)
result = dict(passed=True, bundle_sha256=sha(bundle), product_revision=build['revision'],
              reviewer_agent='codex', reviewer_is_implementer=True,
              independent_of_implementation=False, installed_cases=429,
              install_checks=303, native_safety=3, native_owner=3, native_core=3,
              native_sensor_frames=9, official_cli_controls=17,
              archived_native_controls=3, native_source_identity_equal=True,
              files={str(p): sha(p) for p in files}, product='not_evaluated', capacity='not_evaluated')
with (root / 'offline_review.json').open('x') as stream:
    json.dump(result, stream, indent=2)
    stream.write('\n')
print(json.dumps({k: v for k, v in result.items() if k != 'files'}))
