"""Exercise frozen Python boundaries using existing test doubles; no native node."""
from collections import Counter
from dataclasses import replace
import hashlib
import importlib.util
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
WORKSPACE = Path('/tmp/elfin-capacity-geometry-20261127')
TESTS = WORKSPACE / 'src/luggage_planning/test'
sys.path.insert(0, str(TESTS))


def load(name):
    spec = importlib.util.spec_from_file_location(name, TESTS / (name+'.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


aperture = load('test_aperture_routing')
planner = load('test_joint_operation_planner')
results = []
for complete in (True, False):
    candidate, ik, connections, router = aperture.fixture()
    original = ik.refine
    def fail_outside(scene, target, seed, **kwargs):
        response = original(scene, target, seed, **kwargs)
        if kwargs['request_id'].endswith(':outside'):
            return aperture.SnapshotIKResult(complete, False, 'CONTROL_OUTSIDE_FAILURE')
        return response
    ik.refine = fail_outside
    result, trace = aperture.route((candidate, ik, connections, router))
    phases = Counter(call[3]['request_id'].rsplit(':', 1)[1] for call in ik.calls)
    assert phases['outside'] > 0 and phases['inside'] == phases['outside']
    assert not result.success and result.reason == 'APERTURE_SEARCH_INCOMPLETE'
    assert not connections.calls
    crossings = [row for row in trace if row[0] == 'aperture_crossing_ik']
    assert len(crossings) == phases['outside']
    assert all(row[2:] == ('CONTROL_OUTSIDE_FAILURE', 'double') for row in crossings)
    results.append(dict(control='inside_after_outside_failure', outside_complete=complete,
                        calls=dict(phases), connection_calls=0, final_reason=result.reason,
                        note='Current behavior proved; no changed implementation tested'))

bundle = planner.ports(max_branch_attempts=32, max_branch_attempts_per_candidate=2)
identity, candidate, endpoints, connections, certification, clock, owner = bundle
endpoints.evidence = replace(endpoints.evidence,
    place_branches=(planner.branch('s0', .08), planner.branch('s1', .12)))
original = connections.connect
def fail_carry(scene, start, goal, **kwargs):
    response = original(scene, start, goal, **kwargs)
    if kwargs['request_id'].endswith(':carry'):
        return planner.GeometricConnection(False, False, 'CONTROL_CARRY_FAILURE')
    return response
connections.connect = fail_carry
result = planner.prepare(bundle)
carry_ids = [call[3]['request_id'] for call in connections.calls if call[3]['request_id'].endswith(':carry')]
assert len(carry_ids) == 2 and all(':p0:' in name for name in carry_ids)
assert not certification.calls and result.status == 'SEARCH_INCOMPLETE'
assert ('candidate', 'CANDIDATE_BRANCH_CAP') in result.trace
results.append(dict(control='two_pick_two_place_cap_two', carry_ids=carry_ids,
                    p1_attempted=False, final_status=result.status,
                    note='Current pick-major ordering consumes cap on p0'))
sources = [Path(__file__).resolve()]
sources += [TESTS / (name+'.py') for name in ('test_aperture_routing', 'test_joint_operation_planner',
                                             'test_joint_operation_contracts', 'test_joint_operation_scenes')]
sources += [WORKSPACE / 'src/luggage_planning/luggage_planning/joint_operation' / name
            for name in ('aperture.py', 'planner.py')]
output = HERE / 'baseline_behavior_controls.json'
with output.open('x') as stream:
    json.dump(dict(passed=True, count=len(results), results=results,
                   inputs={str(path):hashlib.sha256(path.read_bytes()).hexdigest() for path in sources}),
              stream, sort_keys=True, indent=2)
    stream.write('\n')
print(json.dumps(results, indent=2))
