"""Capture at the caller boundary and reopen only completed journals."""
import hashlib
import json
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

import pytest

from luggage_planning.joint_operation.admission_replay import digest
from luggage_planning.joint_operation.decision_window import read_decisions, ranking_window, replay_native
from luggage_planning.joint_operation.position_ranking import (
    PositionRankingError, ranking_window as freeze_window,
)
from decision_window_fixture import collect, observed_source
from position_ranking_fixture import CONFIGURATIONS, bindings, prepare


def journal(root):
    path, = root.glob('*/events.jsonl')
    return path.parent


def write_rechecksummed_journal(folder, events):
    raw = ''.join(json.dumps(e) + '\n' for e in events).encode()
    (folder / 'events.jsonl').write_bytes(raw)
    health = folder / 'health.json'
    health.write_text(json.dumps(dict(json.loads(health.read_text()),
        bytes=len(raw), total_bytes=len(raw), events_sha256=hashlib.sha256(raw).hexdigest())))


def test_cursor_state_alone_changes_live_digest_without_changing_positions():
    source = observed_source('batched', 'legacy', 16)
    source.next_batch()
    pending = tuple(source.pending.values())
    first = pending[0]
    snapshots = [freeze_window(source, pending)]
    first.first_spent_s += .5
    snapshots.append(freeze_window(source, pending))
    first.retry_spent_s += .25
    snapshots.append(freeze_window(source, pending))
    first.mark_restarted(0)
    snapshots.append(freeze_window(source, pending))
    work = SimpleNamespace(candidate=first.alternatives[0][0], progress=1, finished=False)
    first.append_cursor(work)
    snapshots.append(freeze_window(source, pending))
    work.progress += 1
    snapshots.append(freeze_window(source, pending))
    work.finished = True
    snapshots.append(freeze_window(source, pending))
    source.close()
    assert all(window.positions == snapshots[0].positions for window in snapshots)
    assert len({w.window_sha256 for w in snapshots}) == len(snapshots)


@pytest.mark.parametrize('mode,policy', CONFIGURATIONS)
def test_full_window_before_truncation_and_identical_restored_grasps(mode, policy, tmp_path):
    seen = []

    def reverse(window):
        seen.append(window)
        return window.native_order[::-1]

    source = observed_source(mode, policy, 16, position_ranker=reverse)
    actual, _ = collect(source, tmp_path)
    records = read_decisions(journal(tmp_path))
    assert [ranking_window(row) for row in records] == seen
    first, last = records
    assert len(first['positions']) == 16 and len(first['bindings']) == 32
    assert len(first['dispatched']) == len(first['pending']) == 8
    assert last['native_order'] == first['pending'][::-1]
    assert last['pending'] == []
    for record, batch in zip(records, actual):
        assert replay_native(record) == tuple(record['native_order'])
        assert record['native_order'][::-1] == record['policy_order']
        lookup = {p['position_id']: p['candidate_ids'] for p in record['positions']}
        assert batch['dispatched'] == [lookup[pid] for pid in record['dispatched']]


def test_yield_regroup_alias_and_empty_exhaustion(tmp_path):
    source = observed_source('batched', 'legacy', 1, rows=[None, *bindings(1)], visit_items=1)
    collect(source, tmp_path)
    yielded, initial, updated, alias, exhausted = read_decisions(journal(tmp_path))
    assert not yielded['exhausted'] and not yielded['positions']
    assert initial['native_order'] == updated['native_order']
    assert len(initial['bindings']) == 1 and len(updated['bindings']) == 2
    assert not alias['positions'] and not alias['exhausted']
    assert not exhausted['positions'] and exhausted['exhausted']


def test_capture_error_changes_health_only_and_never_overwrites_old_request(tmp_path):
    def source():
        return observed_source('canonical', 'legacy', 16)
    expected, _ = collect(source(), '')
    result, _ = collect(source(), tmp_path, limit=4096)
    assert result == expected
    folder = journal(tmp_path)
    original = (folder / 'health.json').read_bytes()
    assert json.loads(original)['error'] == 'T1_BYTE_LIMIT'
    with pytest.raises(ValueError):
        read_decisions(folder)
    repeated, _ = collect(source(), tmp_path)
    assert repeated == result and (folder / 'health.json').read_bytes() == original


def test_observation_serialization_failure_never_changes_dispatch(tmp_path):
    source = observed_source('canonical', 'priority', 8)
    expected, _ = collect(observed_source('canonical', 'priority', 8), '')
    source.observation = lambda: (_ for _ in ()).throw(OSError('disk full'))
    result, _ = collect(source, tmp_path)
    assert result == expected
    assert not json.loads((journal(tmp_path) / 'health.json').read_text())['complete']


@pytest.mark.parametrize('damage', ['truncate', 'digest', 'missing_id', 'cross_request', 'dispatch',
                                    'cursor', 'rehashed_cursor', 'input_order', 'schema', 'downgrade'])
def test_incomplete_or_misbound_journal_refuses_replay(tmp_path, damage):
    collect(observed_source('batched', 'legacy', 16), tmp_path)
    folder = journal(tmp_path)
    path = folder / 'events.jsonl'
    raw = path.read_bytes()
    if damage == 'truncate':
        path.write_bytes(raw[:-2])
    elif damage == 'digest':
        path.write_bytes(raw.replace(b'00-b', b'00-x', 1))
    else:
        events = [json.loads(line) for line in raw.splitlines()]
        window = next(e for e in events if e['event_type'] == 'decision_window')
        if damage == 'missing_id':
            window['positions'].pop()
        elif damage in ('cursor', 'rehashed_cursor'):
            window['cursors'][0]['first_spent_s'] += .5
            if damage == 'rehashed_cursor':
                window['cursor_sha256'] = digest(window['cursors'])
        elif damage == 'input_order':
            window['input_order'].reverse()
        elif damage == 'schema':
            window['decision_schema'] = 'position-decision-v3'
        elif damage == 'downgrade':
            window['decision_schema'] = 'position-decision-v1'
            del window['cursor_sha256']
        elif damage == 'cross_request':
            events[-1]['request_id'] = 'other'
        else:
            events[-1]['dispatched'].reverse()
        write_rechecksummed_journal(folder, events)
    with pytest.raises(ValueError):
        read_decisions(folder)


@pytest.mark.parametrize('mode,policy', CONFIGURATIONS)
@pytest.mark.parametrize('destination', ['ELFIN_PLACEMENT_COLLECTION', 'ELFIN_POSITION_DECISIONS'])
def test_prepare_domain_and_actual_certificate_rejoin(tmp_path, monkeypatch, mode, policy, destination):
    monkeypatch.delenv('ELFIN_PLACEMENT_COLLECTION', raising=False)
    monkeypatch.delenv('ELFIN_POSITION_DECISIONS', raising=False)
    control = prepare(mode, policy)
    monkeypatch.setenv(destination, str(tmp_path))
    assert prepare(mode, policy) == control
    folder = journal(tmp_path)
    rows = read_decisions(folder)
    events = {json.loads(line)['event_type'] for line in (folder / 'events.jsonl').read_text().splitlines()}
    assert {'decision_window', 'decision_dispatch', 'work_dispatch', 'work_finish',
            'certificate_decision', 'search_exit'} <= events
    if destination == 'ELFIN_POSITION_DECISIONS':
        assert events.isdisjoint({'budget', 'frontier', 'search_begin', 'position_ready', 'batch_selection'})
    else:
        assert {'budget', 'frontier', 'search_begin', 'position_ready', 'batch_selection'} <= events
    assert any(row['work_dispatch'] for row in rows)
    assert any(cert['candidate_id'] == control['candidate_id']
               and cert['certificate_id'] == control['certificate_id']
               for row in rows for cert in row['certificate_decisions'])
    domain, = (folder / 'objects').glob('*.json.gz')
    assert rows[0]['observation']['domain_sha256'] == domain.name.split('.')[0]
    assert any(row['observation']['admission_snapshot_sha256'] for row in rows)
    domain.unlink()
    with pytest.raises(ValueError):
        read_decisions(folder)


def test_conflicting_destinations_refuse_startup_before_ros_or_simulation(tmp_path, monkeypatch):
    from luggage_planning.joint_operation.prepare_node import JointOperationPrepareNode
    monkeypatch.setenv('ELFIN_PLACEMENT_COLLECTION', str(tmp_path / 'campaign'))
    monkeypatch.setenv('ELFIN_POSITION_DECISIONS', str(tmp_path / 'decisions'))
    with pytest.raises(ValueError, match='ELFIN_POSITION_DECISIONS'):
        JointOperationPrepareNode()
    script = Path(__file__).resolve().parents[3] / 'scripts/production/simulation.py'
    refused = subprocess.run([sys.executable, str(script), '--evidence', str(tmp_path / 'run'),
                              '--build-receipt', 'missing', '--semantic-deps', 'missing',
                              '--entry-survey-only', '--observation-sources', 'rgbd_lidar'],
                             capture_output=True, text=True)
    assert refused.returncode == 2 and 'ELFIN_POSITION_DECISIONS' in refused.stderr
    assert not list(tmp_path.iterdir())


def test_journal_destination_error_keeps_prepare_result(tmp_path, monkeypatch):
    monkeypatch.delenv('ELFIN_PLACEMENT_COLLECTION', raising=False)
    monkeypatch.delenv('ELFIN_POSITION_DECISIONS', raising=False)
    control = prepare('batched', 'priority')
    blocked = tmp_path / 'unwritable'
    blocked.write_text('occupied')
    monkeypatch.setenv('ELFIN_POSITION_DECISIONS', str(blocked))
    assert prepare('batched', 'priority') == control
    assert blocked.read_text() == 'occupied'


def test_independent_reader_checks_native_ids_and_refuses_loss(tmp_path):
    collect(observed_source('canonical', 'legacy', 16), tmp_path)
    folder = journal(tmp_path)
    script = Path(__file__).resolve().parents[3] / 'scripts/production/collection_capture.py'

    def run():
        return subprocess.run([sys.executable, str(script), '--decisions', str(folder)],
                              capture_output=True, text=True)

    result = run()
    assert result.returncode == 0, result.stderr
    first, last = json.loads(result.stdout)['windows']
    assert first['decision_schema'] == 'position-decision-v2' and first['cursor_digest_bound']
    assert first['native_order'] == first['restored']
    assert first['pending'] == last['restored']
    (folder / 'events.jsonl').write_text('')
    refusal = run()
    assert refusal.returncode == 1 and not json.loads(refusal.stdout)['complete']


def test_legacy_digest_remains_readable_and_reports_unbound_cursors(tmp_path):
    collect(observed_source('batched', 'legacy', 1), tmp_path)
    folder = journal(tmp_path)
    events = [json.loads(line) for line in (folder / 'events.jsonl').read_text().splitlines()]
    window = next(e for e in events if e['event_type'] == 'decision_window')
    window['observation']['configuration_id'] = 'b3023de564fdc597618e31c315ec08f2a617bc7deabb6dfcd0ef9b99e7731c28'
    window['decision_schema'] = 'position-decision-v1'
    del window['cursor_sha256']
    window['window_sha256'] = '1a816a90b51c639fb8f5e8fe447fe1062bea33eed27da8781708052ff5140949'
    write_rechecksummed_journal(folder, events)
    script = Path(__file__).resolve().parents[3] / 'scripts/production/collection_capture.py'
    result = subprocess.run([sys.executable, str(script), '--decisions', str(folder)],
                            capture_output=True, text=True, check=True)
    restored, = json.loads(result.stdout)['windows']
    assert restored['decision_schema'] == 'position-decision-v1'
    assert not restored['cursor_digest_bound']
    assert restored['window_sha256'] == window['window_sha256']


def test_failed_policy_is_diagnostic_only(tmp_path):
    source = observed_source('batched', 'priority', 8, position_ranker=lambda window: ())
    with pytest.raises(PositionRankingError):
        collect(source, tmp_path)
    folder = journal(tmp_path)
    events = [json.loads(line) for line in (folder / 'events.jsonl').read_text().splitlines()]
    assert events[-2]['event_type'] == 'decision_window' and not source.done
    assert events[-1]['event_type'] == 'decision_failure'
    with pytest.raises(ValueError):
        read_decisions(folder)
