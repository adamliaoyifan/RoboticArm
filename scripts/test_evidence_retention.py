"""Behavioral safety controls for evidence file retirement; no live simulation."""
import copy
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import sys

import pytest

spec = importlib.util.spec_from_file_location('retention', Path(__file__).with_name('evidence_retention.py'))
retention = importlib.util.module_from_spec(spec)
spec.loader.exec_module(retention)


@pytest.fixture
def bundle(tmp_path):
    root = tmp_path / 'evidence'
    root.mkdir()
    (root / 'retained').write_text('replay input')
    (root / 'duplicate').write_text('reproducible intermediate')
    classification = dict(protected_prefixes=['active'], delete=[dict(
        path='duplicate', category='reproducible', reason='recreated from retained input',
        proofs=['retained'])])
    return root, classification, tmp_path / 'ledger.jsonl'


def test_dry_run_apply_verify_idempotent(bundle):
    root, classification, ledger = bundle
    plan = retention.create_plan(root, classification)
    assert retention.execute(plan, ledger)['pending_files'] == 1
    assert (root / 'duplicate').exists() and not ledger.exists()
    result = retention.execute(plan, ledger, apply=True)
    assert result['deleted_files'] == 1
    assert result['released_file_allocation_bytes'] == plan['delete'][0]['allocated_bytes']
    assert (root / 'retained').read_text() == 'replay input'
    assert retention.execute(plan, ledger, apply=True)['deleted_files'] == 0
    assert retention.execute(plan, ledger)['pending_files'] == 0
    assert [json.loads(row)['state'] for row in ledger.read_text().splitlines()] == ['intent', 'deleted']


@pytest.mark.parametrize('path', ['../outside', '/tmp/outside', 'a/../outside', './duplicate'])
def test_out_of_root_refused(bundle, path):
    root, classification, _ = bundle
    classification['delete'][0]['path'] = path
    with pytest.raises(retention.Refusal):
        retention.create_plan(root, classification)
    assert (root / 'duplicate').exists()


@pytest.mark.parametrize('directory_link', [False, True])
def test_symlink_refused_without_touching_target(bundle, directory_link):
    root, classification, _ = bundle
    outside = root.parent / 'outside'
    outside.mkdir()
    (outside / 'data').write_text('outside data')
    if directory_link:
        (root / 'link').symlink_to(outside, target_is_directory=True)
        classification['delete'][0]['path'] = 'link/data'
    else:
        (root / 'link').symlink_to(outside / 'data')
        classification['delete'][0]['path'] = 'link'
    with pytest.raises(OSError):
        retention.create_plan(root, classification)
    assert (outside / 'data').read_text() == 'outside data'


@pytest.mark.parametrize('change', ['overwrite', 'replace', 'retained'])
def test_identity_change_refuses_whole_plan(bundle, change):
    root, classification, ledger = bundle
    (root / 'other').write_text('also eligible')
    classification['delete'].append(dict(classification['delete'][0], path='other'))
    plan = retention.create_plan(root, classification)
    target = root / ('retained' if change == 'retained' else 'other')
    if change == 'replace':
        content = target.read_bytes()
        target.unlink()
        target.write_bytes(content)
    else:
        target.write_text('modified')
    with pytest.raises(retention.Refusal, match='changed'):
        retention.execute(plan, ledger, apply=True)
    assert (root / 'duplicate').exists()
    assert not ledger.exists()


def test_active_writer_refused(bundle):
    root, classification, ledger = bundle
    plan = retention.create_plan(root, classification)
    child = subprocess.Popen([sys.executable, '-c',
        'import sys; f=open(sys.argv[1], "a"); print("ready", flush=True); sys.stdin.read()',
        str(root / 'duplicate')], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
    try:
        assert child.stdout.readline().strip() == 'ready'
        with pytest.raises(retention.Refusal, match='in use'):
            retention.execute(plan, ledger, apply=True)
        assert (root / 'duplicate').exists()
    finally:
        child.communicate('done', timeout=5)


def test_protected_prefix_refused(bundle):
    root, classification, _ = bundle
    classification['protected_prefixes'] = ['duplicate']
    with pytest.raises(retention.Refusal, match='protected'):
        retention.create_plan(root, classification)


def test_retained_dependency_cannot_be_deleted(bundle):
    root, classification, _ = bundle
    classification['delete'][0]['proofs'] = ['duplicate']
    with pytest.raises(retention.Refusal, match='retained proof'):
        retention.create_plan(root, classification)


def test_unlogged_absence_refused(bundle):
    root, classification, ledger = bundle
    plan = retention.create_plan(root, classification)
    (root / 'duplicate').unlink()
    with pytest.raises(retention.Refusal, match='missing without'):
        retention.execute(plan, ledger, apply=True)


def test_hardlink_does_not_claim_released_blocks(bundle):
    root, classification, ledger = bundle
    os.link(root / 'duplicate', root / 'other_link')
    plan = retention.create_plan(root, classification)
    result = retention.execute(plan, ledger, apply=True)
    assert result['released_file_allocation_bytes'] == 0
    assert (root / 'other_link').read_text() == 'reproducible intermediate'


def test_replaced_parent_symlink_refuses_apply(bundle):
    root, classification, ledger = bundle
    (root / 'child').mkdir()
    (root / 'duplicate').rename(root / 'child/data')
    classification['delete'][0]['path'] = 'child/data'
    plan = retention.create_plan(root, classification)
    (root / 'child').rename(root.parent / 'moved')
    (root / 'child').symlink_to(root.parent / 'moved', target_is_directory=True)
    with pytest.raises(OSError):
        retention.execute(plan, ledger, apply=True)
    assert (root.parent / 'moved/data').exists()


def test_changed_plan_cannot_reuse_ledger(bundle):
    root, classification, ledger = bundle
    plan = retention.create_plan(root, classification)
    retention.execute(plan, ledger, apply=True)
    changed = copy.deepcopy(plan)
    changed['created_ns'] += 1
    with pytest.raises(retention.Refusal, match='different plan'):
        retention.execute(changed, ledger, apply=True)
