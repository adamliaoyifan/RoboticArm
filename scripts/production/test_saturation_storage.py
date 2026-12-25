import json
from pathlib import Path
import signal
import subprocess
from types import SimpleNamespace

import pytest

import accept_simulation
import newton_clock
import simulation_receipt as receipts
from runtime_metrics import StepStorage, tree_bytes
from simulation_verdict import SATURATION_REASON
from test_simulation_saturation import terminal


EXHAUSTED = 'CAMPAIGN_STORAGE_BUDGET_EXHAUSTED'


@pytest.fixture
def capture(tmp_path, monkeypatch):
    campaign = tmp_path/'campaign'
    world = campaign/'round'/'world'
    driver = world/'operation/driver'
    driver.mkdir(parents=True)
    log = campaign/'previous'/'log'
    log.parent.mkdir()
    log.write_bytes(b'x' * 500)
    manifest, facts = terminal()
    manifest.update(revision='test', release='fixture', asset_schema='test', newton_assets_sha256='asset',
                    exit_code=0, teardown_exit_code=0, residuals_after=[], pid=42)
    manifest['driver'].update(exit_code=1, wait_stop_reason='client_exit')
    receipts.atomic_json(driver/'manifest.json', facts)
    receipts.atomic_json(world/'operation.json', dict(status='INCOMPLETE', reason=SATURATION_REASON))
    receipts.atomic_json(world/'hello.json', dict(dt_ns=10000000, bridge=42, release='fixture',
                                                 version='test', epoch=1))
    (world/'steps.jsonl').write_text('{}\n' * 4000)
    monkeypatch.setattr('runtime_metrics.shutil.disk_usage', lambda path: SimpleNamespace(free=50*1024**3))
    meter = StepStorage(world, manifest['storage'], case_bytes=99999, campaign_bytes=99999,
                        campaign_root=campaign)
    meter.check()
    meter.check()
    (world/'teardown.log').write_bytes(b'x' * 810)
    monkeypatch.setattr('simulation_causes._refusal', lambda *args: dict(
        stage='planning', code='NATIVE_REFUSAL', detail=SATURATION_REASON, counts=dict(completed_boxes=1)))
    monkeypatch.setattr('newton_clock.validate_failure_capture', lambda *args, **kwargs: 500)
    monkeypatch.setattr(accept_simulation, 'check_startup', lambda *args: 'readiness.json')
    monkeypatch.setattr(accept_simulation, 'check_decision', lambda *args: {})
    monkeypatch.setattr('chain_execution.check_scans', lambda *args: {})
    monkeypatch.setattr('chain_execution.checked_paths', lambda *args: {})
    monkeypatch.setattr('chain_timing.checked_boxes', lambda *args: [])
    monkeypatch.setattr(accept_simulation, 'saturation_summary', lambda *args: {})

    def judge(command, **kwargs):
        row = accept_simulation.evaluate(world, manifest, command[-1])
        receipts.atomic_json(Path(command[command.index('--output')+1]), row)
        return subprocess.CompletedProcess(command, row['exit_code'], json.dumps(row), '')

    monkeypatch.setattr(receipts, '_run_judge', judge)
    return world, manifest, log


def seal(world, manifest):
    receipts.atomic_json(world/'manifest.json', manifest)
    return receipts.seal(world, manifest['run_id'])


def exact_limits(world, manifest, log):
    pin = seal(world, manifest)
    row = accept_simulation.evaluate(world, manifest, pin)
    assert row['verdict'] == 'PASS', row['first_failure']
    receipts.atomic_json(world/'acceptance.json', row)
    size = sum(p.stat().st_size for p in world.rglob('*') if p.is_file())
    (world/'acceptance.json').unlink()
    (world/'evidence.json').unlink()
    manifest['storage'].update(case_limit_bytes=size, campaign_limit_bytes=size + log.stat().st_size)
    receipts.atomic_json(world/'manifest.json', manifest)
    return size


@pytest.mark.parametrize('limit', ['case_limit_bytes', 'campaign_limit_bytes'])
def test_judge_charges_pending_receipt_and_seal_once(capture, limit):
    world, manifest, log = capture
    size = exact_limits(world, manifest, log)
    manifest['storage'][limit] -= 1
    pin = seal(world, manifest)
    row = accept_simulation.evaluate(world, manifest, pin)
    assert row['verdict'] == 'FAIL'
    assert row['first_failure']['code'] == EXHAUSTED
    assert not (world/'acceptance.json').exists()
    manifest['storage'][limit] += 1
    pin = seal(world, manifest)
    row = accept_simulation.evaluate(world, manifest, pin)
    assert row['verdict'] == 'PASS'
    receipts.atomic_json(world/'acceptance.json', row)
    assert tree_bytes(world) == size
    assert row['checks']['recording']['storage'] == dict(
        manifest_bytes=(world/'manifest.json').stat().st_size,
        seal_bytes=(world/'evidence.json').stat().st_size,
        acceptance_bytes=(world/'acceptance.json').stat().st_size, run_bytes=size)
    log.write_bytes(b'z' * size)
    assert accept_simulation.evaluate(world, manifest, pin) == row
    moved = world.rename(world.parents[2]/'relocated')
    assert accept_simulation.evaluate(moved, manifest, pin) == row
    with (moved/'acceptance.json').open('ab') as stream:
        stream.write(b' ')
    assert accept_simulation.evaluate(moved, manifest, pin)['first_failure']['code'] == EXHAUSTED


@pytest.mark.parametrize('fault', ['exact', 'case', 'campaign', 'late_log', 'late_seal', 'low_free', 'short_sample'])
def test_publication_rechecks_live_storage_and_preserves_refusal(capture, monkeypatch, fault):
    world, manifest, log = capture
    size = exact_limits(world, manifest, log)
    storage = manifest['storage']
    if fault in ('case', 'campaign'):
        storage[fault + '_limit_bytes'] -= 1
    if fault == 'short_sample':
        storage['campaign_limit_bytes'] = storage['campaign_bytes'] + 100
    if fault == 'low_free':
        monkeypatch.setattr('runtime_metrics.shutil.disk_usage',
                            lambda path: SimpleNamespace(free=storage['reserve_bytes'] - 1))
    if fault in ('late_log', 'late_seal'):
        judge = receipts._run_judge

        def grow(*args, **kwargs):
            result = judge(*args, **kwargs)
            assert result.returncode == 0
            with (log if fault == 'late_log' else world/'evidence.json').open('ab') as stream:
                stream.write(b' ')
            return result

        monkeypatch.setattr(receipts, '_run_judge', grow)
    receipts.atomic_json(world/'manifest.json', manifest)
    code = receipts.adjudicate(world, manifest)
    row = json.loads((world/'acceptance.json').read_bytes())
    saved = json.loads((world/'manifest.json').read_bytes())
    assert code == row['exit_code'] == int(fault != 'exact')
    assert receipts.verify_seal(world, saved, row['seal_sha256'])
    assert accept_simulation.evaluate(world, saved, row['seal_sha256']) == row
    if fault == 'exact':
        assert tree_bytes(world) == size and row['verdict'] == 'PASS'
        return
    assert saved['outcome'] != 'SATURATION_CAPTURED'
    assert not saved['capture_complete'] and not saved['replay_possible']
    assert saved['first_failure']['detail'] == row['first_failure']['detail'] == SATURATION_REASON
    assert saved['secondary_failures'][0]['code'] == row['secondary_failures'][0]['code'] == EXHAUSTED


@pytest.mark.parametrize('phase', ['campaign', 'publication', 'io_error'])
def test_cancellation_during_rejection_keeps_both_failures(capture, monkeypatch, phase):
    world, manifest, log = capture
    exact_limits(world, manifest, log)
    monkeypatch.setattr(newton_clock, '_capture', lambda *args: (world, manifest))
    replace = Path.replace
    published = []

    def publish(path, target):
        result = replace(path, target)
        if target == world/'acceptance.json':
            published.append(json.loads(target.read_bytes()))
            if phase == 'publication' and len(published) == 1:
                signal.raise_signal(signal.SIGTERM)
        return result

    def count(path):
        if path == log.parent.parent:
            if phase != 'publication':
                signal.raise_signal(signal.SIGINT)
            if phase == 'io_error':
                raise OSError('campaign unavailable')
            with log.open('ab') as stream:
                stream.write(b'!')
        return tree_bytes(path)

    monkeypatch.setattr(Path, 'replace', publish)
    monkeypatch.setattr('runtime_metrics.tree_bytes', count)
    assert newton_clock.run(None, None, None, None) == 1
    assert published and all(row['verdict'] == 'FAIL' for row in published)
    saved = json.loads((world/'manifest.json').read_bytes())
    row = published[-1]
    assert accept_simulation.evaluate(world, saved, row['seal_sha256']) == row
    for record in (saved, row):
        assert record['first_failure']['detail'] == SATURATION_REASON
        assert [e['code'] for e in record['secondary_failures']] == [
            'STORAGE_CHECK_FAILED' if phase == 'io_error' else EXHAUSTED, 'CANCELLED']


@pytest.mark.parametrize('target,code', [('evidence.json', 'AUDIT_FAILED'),
                                         ('acceptance.json', 'STORAGE_CHECK_FAILED')])
def test_write_failure_cannot_leave_success(capture, monkeypatch, target, code):
    world, manifest, log = capture
    exact_limits(world, manifest, log)
    replace = Path.replace
    failed = False

    def publish(path, destination):
        nonlocal failed
        if destination == world/target and not failed:
            failed = True
            raise OSError('storage unavailable')
        return replace(path, destination)

    monkeypatch.setattr(Path, 'replace', publish)
    assert receipts.adjudicate(world, manifest) == 1
    row = json.loads((world/'acceptance.json').read_bytes())
    saved = json.loads((world/'manifest.json').read_bytes())
    assert row['verdict'] == 'FAIL' and saved['outcome'] != 'SATURATION_CAPTURED'
    assert row['first_failure']['detail'] == saved['first_failure']['detail'] == SATURATION_REASON
    assert row['secondary_failures'][0]['code'] == saved['secondary_failures'][0]['code'] == code
    assert accept_simulation.evaluate(world, saved, row['seal_sha256']) == row


def test_failed_rejection_write_withdraws_provisional_seal(capture, monkeypatch):
    world, manifest, log = capture
    exact_limits(world, manifest, log)
    log.write_bytes(b'x' * 501)
    replace = Path.replace

    def publish(path, destination):
        if destination == world/'manifest.json':
            raise OSError('cannot save rejection')
        return replace(path, destination)

    monkeypatch.setattr(Path, 'replace', publish)
    with pytest.raises(OSError, match='cannot save rejection'):
        receipts.adjudicate(world, manifest)
    assert not (world/'acceptance.json').exists()
    assert not (world/'evidence.json').exists()
    assert accept_simulation.evaluate(world, json.loads((world/'manifest.json').read_bytes()))['exit_code'] == 1
