from hashlib import sha256
import json
import os
from pathlib import Path
import subprocess
import sys

import pytest

ROOT = Path(__file__).resolve().parents[2]
GENERATOR = ROOT/'src/luggage_decision_core/test/fixed_base_cases.py'
DESCRIPTION = ROOT/'src/luggage_description'


def generate(out):
    env = dict(os.environ, PYTHONPATH=str(DESCRIPTION))
    subprocess.run([sys.executable, str(GENERATOR), '--out', str(out)], env=env, check=True)
    return [json.loads(line) for line in (out/'cases.jsonl').read_bytes().splitlines()]


def test_deploy_world_y_controls(tmp_path):
    rows = {r['case_id']: r['inputs']['station'] for r in generate(tmp_path/'matrix')}
    zero = rows['current-fixed-1']
    base, table, point = rows['base-fixed-1'], rows['platform-fixed-1'], rows['current-fixed-2']
    assert zero['base_world'][0] == [0., 0., .86]
    assert zero['pickup_world'][0] == [1., 0., .86]
    assert base['base_world'][0] == [0., .10, .86]
    assert base['pickup_world'] == zero['pickup_world']
    assert base['platform_world'] == point['platform_world'] == zero['platform_world']
    assert table['platform_world'][0] == [1., .10, 0.]
    assert table['pickup_world'] == point['pickup_world']
    assert table['pickup_world'][0] == [1., .10, .86]
    assert table['base_world'] == point['base_world'] == zero['base_world']
    assert all(r['container_world'] == zero['container_world'] for r in rows.values())


def test_manifest_is_reproducible_and_development_is_isolated(tmp_path):
    first, second = tmp_path/'a', tmp_path/'b'
    rows = generate(first)
    assert rows == generate(second)
    sums = (first/'SHA256SUMS').read_bytes()
    assert sums == (second/'SHA256SUMS').read_bytes()
    files = {line.split()[1]: line.split()[0] for line in sums.decode().splitlines()}
    assert set(files) == {'split.json', 'cases.jsonl', 'development.jsonl'}
    for name, digest in files.items():
        assert sha256((first/name).read_bytes()).hexdigest() == digest
    split = json.loads((first/'split.json').read_bytes())
    scene = DESCRIPTION/'config'/split['scene']
    assert split['scene_sha256'] == sha256(scene.read_bytes()).hexdigest()
    dev = [json.loads(line) for line in (first/'development.jsonl').read_bytes().splitlines()]
    blind = [r for r in rows if r['split'] == 'holdout']
    assert dev == [r for r in rows if r['split'] == 'development']
    assert split['development'] == [r['case_id'] for r in dev]
    assert split['holdout'] == [r['case_id'] for r in blind]
    assert (len(dev), len(blind)) == (29, 16)
    for key in ('case_id', 'run_id', 'sequence_id', 'layout_id'):
        assert {r[key] for r in dev}.isdisjoint(r[key] for r in blind)
    assert {r['size_id'] for r in blind} - {r['size_id'] for r in dev}
    assert {r['layout_id'] for r in dev} == {'current', 'base', 'platform', 'joint'}
    assert {r['stage'] for r in dev} >= {'empty', 'half', 'late'}
    assert {r['stage'] for r in blind} >= {'stepped', 'narrow', 'occluded'}
    for group in (dev, blind):
        assert {r['mix'] for r in group} == {'fixed', 'mixed'}
        assert all(r['source'] == 'synthetic' and r['inputs']['box']['mass_kg'] == 2. for r in group)
    with pytest.raises(subprocess.CalledProcessError):
        generate(first)
