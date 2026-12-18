"""Behavior tests for the failed-run cause adapter against real archives."""

import json
import os
from pathlib import Path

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


def test_refusal_after_two_verified_cycles(monkeypatch):
    import simulation_causes as causes
    root, manifest = _archive('19-architecture/8707dada/Ccapacity/world')
    [event] = failure_events(root, manifest)
    assert event['code'] == 'NATIVE_REFUSAL'
    assert event['counts'] == dict(completed_boxes=2, execute_goals=0, vacuum_requests=0,
                                   prior_execute_goals=2, prior_vacuum_requests=4)
    facts, counts = causes._dispatch_counts(root)
    monkeypatch.setattr(causes, '_dispatch_counts', lambda _: (facts, counts))
    counts['execute_goals'] += 1
    assert failure_events(root, manifest)[0]['code'] == 'REFUSAL_DISPATCHED'
    counts['execute_goals'] -= 1
    facts['cycles'][-1]['pickup_identity']['expected_generation'] = 3
    assert failure_events(root, manifest)[0]['code'] == 'REFUSAL_EVIDENCE_INCOMPLETE'
