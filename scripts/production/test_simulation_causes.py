"""Behavior tests for the failed-run cause adapter against real archives."""

import hashlib
import json
import os
from pathlib import Path
import shutil

import pytest

from simulation_causes import STAGES, failure_events

EVIDENCE = Path(os.environ.get(
    'NEWTON_HISTORY', 'docs/status/evidence/newton-migration'))

DUAL15 = '12/ae672ae5*/dual15/world'
DUAL17 = '12/f48d1753*/dual17/world'
DUAL24 = '12/dd17f2ec*/dual24/world'
DUAL25 = '12/dd17f2ec*/dual25/world'
DUAL26 = '12/cf3cc123*/dual26/world'
DUAL27 = '12/cf3cc123*/dual27/world'
DUAL28 = '18-floor/31786d76/dual28/world'
DUAL01 = '12/f6950def*/dual01/world'
C1 = '19-architecture/000b9e57/C1/world'
MEASURED = '19-architecture/8707dada/Ccapacity/world'
TRUTH = '../sim-mainline/w1_capacity_10r.20261223_f58c67d8/R05/world'


def _archive(pattern):
    roots = sorted(EVIDENCE.glob(pattern))
    root = roots[0] if roots else EVIDENCE / pattern
    if not (root / 'manifest.json').exists():
        pytest.skip(f'archive missing: {pattern}')
    return root, json.loads((root / 'manifest.json').read_text())


def _minimal_root(tmp_path, manifest, operation=None):
    (tmp_path / 'manifest.json').write_text(json.dumps(manifest))
    if operation is not None:
        (tmp_path / 'operation.json').write_text(json.dumps(operation))
    return tmp_path


def test_success_runs_report_no_failure():
    for pattern in (DUAL15, DUAL28):
        root, manifest = _archive(pattern)
        assert failure_events(root, manifest) == []


def test_ready_run_reports_no_failure():
    root, manifest = _archive(DUAL01)
    assert failure_events(root, manifest) == []


def test_native_refusal_with_search_deadline_dispatches_nothing():
    root, manifest = _archive(DUAL17)
    [event] = failure_events(root, manifest)
    assert event['stage'] == 'planning'
    assert event['code'] == 'NATIVE_REFUSAL'
    assert 'SEARCH_DEADLINE' in event['detail']
    assert event['counts'] == {'execute_goals': 0, 'vacuum_requests': 0}
    assert event['evidence'] == 'operation.json'


def test_repeat_run_is_deterministic():
    root, manifest = _archive(DUAL17)
    assert failure_events(root, manifest) == failure_events(root, manifest)


def test_detection_timeout_without_release():
    root, manifest = _archive(DUAL24)
    [event] = failure_events(root, manifest)
    assert event['stage'] == 'perception'
    assert event['code'] == 'DETECTION_TIMEOUT'
    assert 'TIMEOUT' in event['detail']
    assert event['counts'] == {'execute_goals': 0}


def test_held_payload_collision_first_cause_is_physics_not_clock():
    root, manifest = _archive(DUAL25)
    [event] = failure_events(root, manifest)
    assert event['stage'] == 'physics'
    assert event['code'] == 'HELD_PAYLOAD_COLLISION'
    assert event['evidence'] == 'failure.json'
    assert 'carryon' in event['detail'] and 'uld' in event['detail']
    assert 'CLOCK' not in event['code']


@pytest.mark.parametrize('pattern,matched', [(DUAL26, 258), (DUAL27, 259)])
def test_post_place_coverage_failed(pattern, matched):
    root, manifest = _archive(pattern)
    [event] = failure_events(root, manifest)
    assert event['stage'] == 'execution'
    assert event['code'] == 'POST_PLACE_COVERAGE_FAILED'
    assert event['counts'] == {'matched_columns': matched, 'expected_columns': 475}
    assert event['evidence'].endswith('_explore_side_completion.json.gz')


def test_modern_c1_collision_with_clean_teardown():
    root, manifest = _archive(C1)
    [event] = failure_events(root, manifest)
    assert event['stage'] == 'physics'
    assert event['code'] == 'HELD_PAYLOAD_COLLISION'


def test_cancelled_run(tmp_path):
    manifest = {'outcome': 'CANCELLED',
                'first_failure': {'stage': 'session', 'code': 'CANCELLED'}}
    root = _minimal_root(tmp_path, manifest)
    [event] = failure_events(root, manifest)
    assert event['stage'] == 'infrastructure'
    assert event['code'] == 'CANCELLED'


def test_collision_then_teardown_failure_keeps_collision_first(tmp_path):
    manifest = {'outcome': 'HELD_PAYLOAD_COLLISION', 'teardown_exit_code': 1,
                'first_failure': {'stage': 'backend', 'code': 'HELD_PAYLOAD_COLLISION',
                                  'detail': 'held payload collision'}}
    (tmp_path / 'failure.json').write_text(json.dumps({'detail': 'held payload collision'}))
    events = failure_events(tmp_path, manifest)
    assert [event['code'] for event in events] == ['HELD_PAYLOAD_COLLISION', 'TEARDOWN_FAILED']
    assert events[0]['stage'] == 'physics'
    assert events[1]['stage'] == 'teardown'


def test_raw_outcome_fallback_without_explicit_record(tmp_path):
    manifest = {'outcome': 'OPERATION_INCOMPLETE'}
    root = _minimal_root(tmp_path, manifest)
    [event] = failure_events(root, manifest)
    assert event['stage'] == 'infrastructure'
    assert event['code'] == 'OPERATION_INCOMPLETE'


def test_unknown_success_shape_yields_empty(tmp_path):
    manifest = {'outcome': 'SOME_UNKNOWN_OK'}
    root = _minimal_root(tmp_path, manifest)
    assert failure_events(root, manifest) == []


def test_first_failure_fallback(tmp_path):
    manifest = {'outcome': 'OPERATION_INCOMPLETE',
                'first_failure': {'stage': 'startup', 'code': 'CONTROLLER_MISSING',
                                  'detail': 'no ack for controllers request'}}
    root = _minimal_root(tmp_path, manifest)
    [event] = failure_events(root, manifest)
    assert event['stage'] == 'infrastructure'
    assert event['code'] == 'CONTROLLER_MISSING'
    assert event['evidence'] == 'manifest.json'


ALL_ARCHIVES = (DUAL15, DUAL17, DUAL24, DUAL25, DUAL26, DUAL27, DUAL28, C1)


def test_all_archive_events_match_schema():
    for pattern in ALL_ARCHIVES:
        root, manifest = _archive(pattern)
        for event in failure_events(root, manifest):
            assert event['stage'] in STAGES
            assert isinstance(event['code'], str) and event['code']
            assert isinstance(event['detail'], str) and event['detail']
            assert not Path(event['evidence']).is_absolute()
            assert (root / event['evidence']).exists()
            for value in event.get('counts', {}).values():
                assert isinstance(value, int)


def test_no_event_invents_a_clock_domain():
    for pattern in ALL_ARCHIVES:
        root, manifest = _archive(pattern)
        for event in failure_events(root, manifest):
            if 'clock_domain' in event:
                source = json.loads((root/event['evidence']).read_bytes())
                assert event['clock_domain'] == 'monotonic'
                assert event['monotonic_s'] == source['monotonic_s']


def test_adapter_is_read_only():
    root, manifest = _archive(DUAL17)
    before = {str(p): p.stat().st_mtime_ns for p in root.rglob('*')}
    failure_events(root, manifest)
    after = {str(p): p.stat().st_mtime_ns for p in root.rglob('*')}
    assert before == after


@pytest.mark.parametrize('cancel_at,expected', [(2, 'CANCELLED'), (4, 'HELD_PAYLOAD_COLLISION')])
def test_same_clock_order_and_cleanup(tmp_path, cancel_at, expected):
    manifest = dict(first_failure=dict(code='CANCELLED', monotonic_s=cancel_at), teardown_exit_code=1)
    (tmp_path/'failure.json').write_text(json.dumps(dict(
        detail='held payload collision', monotonic_s=3, sim_ns=1)))
    events = failure_events(tmp_path, manifest)
    assert events[0]['code'] == expected
    assert {e['code'] for e in events[:2]} == {'CANCELLED', 'HELD_PAYLOAD_COLLISION'}
    assert events[2]['code'] == 'TEARDOWN_FAILED'


def test_outer_clock_label_alone_does_not_prove_a_clock_fault(tmp_path):
    events = failure_events(tmp_path, {'outcome': 'CLOCK_FAILED'})
    assert events[0]['code'] == 'CAUSE_UNKNOWN'


def _copy_refusal(root, target):
    driver = target/'operation/driver'
    driver.mkdir(parents=True)
    for name in ('hello.json', 'operation.json', 'platform.json', 'vacuum.jsonl', 'lidar_frames.jsonl'):
        shutil.copyfile(root/name, target/name)
    for pattern in ('manifest.json', 'prepare_trace*.json', '*_prepare_*.cdr', '*_execute_*.cdr',
                    '*_top_domain.cdr', '*_pickup_acquisition_receipt.cdr'):
        for path in (root/'operation/driver').glob(pattern):
            shutil.copyfile(path, driver/path.name)
    return driver


def test_measured_refusal_requires_prior_acquisition(tmp_path):
    root, manifest = _archive(MEASURED)
    assert manifest['size_source'] == 'measured'
    driver = _copy_refusal(root, tmp_path)
    shutil.copyfile(root/'camera.jsonl', tmp_path/'camera.jsonl')
    shutil.copytree(root/'pickup', tmp_path/'pickup')
    [event] = failure_events(tmp_path, manifest)
    assert event['code'] == 'NATIVE_REFUSAL'
    assert event['counts'] == dict(completed_boxes=2, execute_goals=0, vacuum_requests=0,
                                   prior_execute_goals=2, prior_vacuum_requests=4)
    foreign = dict(manifest, newton_assets_sha256='0'*64)
    assert failure_events(tmp_path, foreign)[0]['code'] == 'REFUSAL_EVIDENCE_INCOMPLETE'
    min(driver.glob('*_pickup_acquisition_receipt.cdr')).unlink()
    assert failure_events(tmp_path, manifest)[0]['code'] == 'REFUSAL_EVIDENCE_INCOMPLETE'


@pytest.fixture(scope='module')
def truth_steps(tmp_path_factory):
    # The step reader rejects symlinks. Share one private copy of the 1.2 GiB trace.
    root, _ = _archive(TRUTH)
    return shutil.copyfile(root/'steps.jsonl', tmp_path_factory.mktemp('truth')/'steps.jsonl')


@pytest.mark.parametrize('fault', [
    None, 'missing_truth', 'corrupt_truth', 'wrong_mode', 'wrong_generation',
    'wrong_prior_generation', 'foreign_response', 'goal', 'vacuum'])
def test_truth_refusal_after_five_cycles(tmp_path, truth_steps, fault):
    root, manifest = _archive(TRUTH)
    assert manifest['size_source'] == 'simulation_truth'
    driver = _copy_refusal(root, tmp_path)
    (tmp_path/'steps.jsonl').hardlink_to(truth_steps)
    truth = shutil.copyfile(root/'truth_pickup.jsonl', tmp_path/'truth_pickup.jsonl')
    index = driver/'manifest.json'
    facts = json.loads(index.read_bytes())
    if fault is None:
        [event] = failure_events(tmp_path, manifest)
        assert event['code'] == 'NATIVE_REFUSAL'
        assert event['counts'] == dict(completed_boxes=5, execute_goals=0, vacuum_requests=0,
                                       prior_execute_goals=5, prior_vacuum_requests=10)
        return
    if fault == 'missing_truth':
        truth.unlink()
    elif fault == 'corrupt_truth':
        rows = list(map(json.loads, truth.read_text().splitlines()))
        rows[0]['pose'][0] += 1
        truth.write_text(''.join(json.dumps(row)+'\n' for row in rows))
    elif fault == 'wrong_mode':
        manifest['size_source'] = 'measured'
    elif fault in ('wrong_generation', 'wrong_prior_generation'):
        cycle = facts['cycles'][-1 if fault == 'wrong_generation' else -2]
        cycle['pickup_identity']['expected_generation'] -= 2
        index.write_text(json.dumps(facts))
    elif fault == 'foreign_response':
        # Another SEARCH_DEADLINE, with a valid digest but a different request ID.
        other, _ = _archive(TRUTH.replace('/R05/', '/R06/'))
        reply = facts['cycles'][-1]['prepare_records'][-1]
        foreign = max((other/'operation/driver').glob('*_prepare_response.cdr'))
        shutil.copyfile(foreign, driver/reply)
        record = next(r for r in facts['records'] if r['file'] == reply)
        record.update(sha256=hashlib.sha256(foreign.read_bytes()).hexdigest(),
                      bytes=foreign.stat().st_size)
        index.write_text(json.dumps(facts))
    elif fault == 'goal':
        (driver/'9999_execute_goal.cdr').touch()
    elif fault == 'vacuum':
        with (tmp_path/'vacuum.jsonl').open('a') as stream:
            stream.write('{"request":"unexpected"}\n')
    [event] = failure_events(tmp_path, manifest)
    assert event['code'] == ('REFUSAL_DISPATCHED' if fault in ('goal', 'vacuum')
                             else 'REFUSAL_EVIDENCE_INCOMPLETE')
