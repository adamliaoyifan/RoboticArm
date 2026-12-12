from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
import hashlib
import json
import os
import time

import pytest

from luggage_planning.joint_operation.position_ranking import (
    PositionObservation, PositionRankingError, PositionRankingWindow, RankedPosition)
from luggage_planning.joint_operation.ranker_client import open_ranker
from luggage_planning.joint_operation.ranker_selection import validate_selection


def window(n=16):
    rows = tuple(RankedPosition(f'id-{i:03d}', ((i/16., .5, .68), 'wdh', ()), (), i,
                                'floor', ('candidate',)) for i in range(n))
    return PositionRankingWindow('r', 1, time.monotonic()+30,
                                 PositionObservation(geometry_hash='scene'), rows, None, n, True)


@pytest.fixture
def selection(tmp_path, monkeypatch):
    path = tmp_path/'model.safetensors'
    path.write_bytes(b'fixture')
    data = dict(architecture='linear-v1', features='position-v1', dtype='float32',
                normalization='identity-v1', geometry='scene',
                columns=['x_container_m','y_container_m','z_container_m','swapped_xy'],
                weights_sha256=hashlib.sha256(path.read_bytes()).hexdigest())
    manifest = tmp_path/'model.json'
    manifest.write_text(json.dumps(data))
    receipt = dict(data, manifest_sha256=hashlib.sha256(manifest.read_bytes()).hexdigest(),
                   device='cpu', inference='packing-ml/1')
    worker = tmp_path/'worker'
    worker.write_text("""#!/usr/bin/python3
import json, os, time, sys
mode = os.getenv('WORKER_FAULT')
receipt = %r
if mode == 'receipt': receipt['geometry'] = 'other'
print(json.dumps(dict(type='ready', receipt=receipt)), flush=True)
for line in sys.stdin:
    row = json.loads(line)
    row.update(type='scores', scores=list(range(len(row['ids']))))
    if mode == 'timeout': time.sleep(2)
    if mode == 'exit': break
    if mode == 'late': row['window'] = 'stale'
    if mode == 'missing': row['ids'].pop()
    if mode == 'duplicate': row['ids'][0] = row['ids'][1]
    if mode == 'nan': row['scores'][0] = float('nan')
    if mode == 'bool': row['scores'][0] = True
    if mode == 'short': row['scores'].pop()
    if mode == 'tie': row['scores'] = [0]*len(row['ids'])
    print(json.dumps(row), flush=True)
""" % receipt)
    worker.chmod(0o700)
    monkeypatch.setenv('PACKING_ML_EXECUTABLE', str(worker))
    return validate_selection('learned', str(path), 'canonical', 'scene')


@pytest.mark.parametrize('fault', ['receipt', 'timeout', 'late', 'exit', 'missing', 'duplicate',
                                    'nan', 'bool', 'short'])
def test_no_fallback(selection, monkeypatch, fault):
    monkeypatch.setenv('WORKER_FAULT', fault)
    with pytest.raises(PositionRankingError):
        with open_ranker(selection, 'scene') as rank:
            rank(window())


@pytest.mark.parametrize('mode', ['legacy', 'shared', 'joint'])
def test_incompatible_search(selection, mode):
    with pytest.raises(ValueError):
        validate_selection('learned', selection.policy_weights, mode)


def test_selection_and_replacement(selection):
    weights = selection.policy_weights
    for mode, path in (('native', weights), ('hybrid', ''), ('unknown', weights)):
        with pytest.raises(ValueError):
            validate_selection(mode, path, 'canonical')
    with open_ranker(validate_selection('native', '', 'canonical'), 'scene') as rank:
        assert rank is None
    with open_ranker(selection, 'scene') as rank:
        with open(weights, 'wb') as f:
            f.write(b'swapped')
        assert rank(window())[0] == 'id-015'
        with pytest.raises(ValueError, match='WEIGHTS_SHA256'):
            validate_selection('learned', weights, 'canonical')


def test_empty_and_deadline(selection):
    for w in [window(0), replace(window(), deadline_s=time.monotonic()-1)]:
        with open_ranker(selection, 'scene') as rank:
            with pytest.raises(PositionRankingError):
                rank(w)
            assert 'error' in rank.last_decision


def test_private_pipe(selection, monkeypatch):
    windows = [window(i) for i in (10, 3, 6, 16)]
    with open_ranker(selection, 'scene') as rank, ThreadPoolExecutor(4) as pool:
        assert list(pool.map(rank, windows)) == [w.native_order[::-1] for w in windows]
    with open_ranker(replace(selection, position_ranker='hybrid'), 'scene') as rank:
        w = windows[0]
        assert rank(w) == w.native_order[3::-1] + w.native_order[4:]
    monkeypatch.setenv('WORKER_FAULT', 'tie')
    with open_ranker(selection, 'scene') as rank:
        assert rank(replace(w, positions=w.positions[::-1])) == w.native_order


@pytest.mark.skipif(not os.environ.get('PACKING_WA'), reason='requires P04 calibration release')
def test_release_switch():
    first = []
    for name in ('PACKING_WA', 'PACKING_WB', 'PACKING_WA'):
        path = os.environ[name]
        from pathlib import Path
        geometry = json.loads(Path(path).with_name('model.json').read_bytes())['geometry']
        w = replace(window(), observation=PositionObservation(geometry_hash=geometry))
        with open_ranker(validate_selection('learned', path, 'batched', geometry), geometry) as rank:
            first.append(rank(w)[0])
            rank._worker.kill()
            rank._worker.wait()
            with pytest.raises(PositionRankingError):
                rank(w)
    assert first[0] == first[2] != first[1]
