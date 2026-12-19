import gzip
from hashlib import sha256
import json
from pathlib import Path
import shutil
import subprocess
import sys

import numpy as np
import pytest


@pytest.fixture(scope='module')
def fixture(tmp_path_factory):
    root = tmp_path_factory.mktemp('r1948')
    script = root / 'integration/C3/compare.py'
    script.parent.mkdir(parents=True)
    shutil.copyfile(Path(__file__).with_name('compare.py'), script)
    run = root / 'reference'
    folder = run / 'candidate'
    folder.mkdir(parents=True)
    (run / 'revision').write_text('6d4947eb15b0d53024ee8e4c04ce16bee83ad8bf')
    (run / 'exit').write_text('0')
    (run / 'git-status.txt').touch()
    (run / 'input').mkdir()
    (run / 'input/map.checkpoint').write_bytes(b'map')
    manifest = sha256(b'map').hexdigest() + '  input/map.checkpoint\n'
    (root / 'r1948.sha256').write_text(manifest)
    (run / 'inputs.sha256').write_text(manifest)
    for name in ('columns.csv', 'native.bin', 'paired26-delta.csv', 'stress47-delta.csv'):
        (folder / name).write_bytes(b'snapshot')
    summary = {}
    comparison = ['case,0,90,180,270,unique,added,lost']
    cases = {'P3': [(0, 6), (0, 42)], 'P1': [(552, 316), (690, 544)],
             'paired26': [(0, 6), (0, 42)], 'stress47': [(109, 50), (227, 162)]}
    for plane, sizes in cases.items():
        np.savez(folder / f'{plane}-masks.npz', band=[True], holes=[False],
                 conflicts=[False], tops=[np.nan])
        for box, (straight, rotated), total in zip('AB', sizes, (32244, 34128)):
            key = f'{plane}-{box}'
            ranked = []
            trace = ['id,angle,x,y,coverage,measured,margin_m,contact,contact_margin_m,production_accepted,'
                     'production_reason,nominal_block,penetration_columns,release_block,approach_block,reason']
            for angle, count in ((0, straight), (90, rotated)):
                for i in range(count):
                    x, y = i % 100, i // 100
                    identity = f'c{x:03}_{y:03}_f{angle // 90}_h0'
                    window = dict(x=x, y=y, width=30, depth=40, angle=angle, center=[x, y, 1.4])
                    ranked.append(dict(id=identity, headings_deg=[angle, angle+180], window=window,
                                       production_reason='unknown_above_floor'))
                    trace.append(f'{identity},{angle},{x},{y},0.6,0.5,,,,False,unknown_above_floor,,,,,')
            rejected = total - len(ranked)
            trace.extend(f'rejected{i},0,0,0,0.1,0.1,,,,,,,,,,coverage' for i in range(rejected))
            with gzip.open(folder / f'{key}-windows.csv.gz', 'wt', compresslevel=1) as stream:
                stream.write('\n'.join(trace))
            counts = {'0': straight, '90': rotated, '180': straight, '270': rotated}
            reasons = {'0/coverage': rejected, '90/passed': rotated}
            if straight:
                reasons['0/passed'] = straight
            selection = dict(source={'content_sha256': 'map'}, mask_sha256='mask')
            collision = 'map' if plane in ('P1', 'P3') else plane
            data = dict(case=key, counts=counts, selection=selection, collision_map=collision,
                        reasons=reasons, shortlist=[p['id'] for p in ranked[:8]])
            summary[key] = dict(data, seconds=1, rss_kib=1)
            (folder / f'{key}-rank.json').write_text(json.dumps(dict(data, ranked=ranked)))
            comparison.append(f'{key},{straight},{rotated},{straight},{rotated},{len(ranked)},0,0')
    (folder / 'summary.json').write_text(json.dumps(summary))
    (folder / 'comparison.csv').write_text('\n'.join(comparison))
    return script, run


@pytest.fixture
def replay(fixture, tmp_path):
    script, source = fixture
    reference = shutil.copytree(source, tmp_path / 'reference')
    candidate = shutil.copytree(source, tmp_path / 'candidate')
    (candidate / 'revision').write_text('b' * 40)
    return script, reference, candidate, tmp_path / 'out.json'


def verdict(replay, code, reason=''):
    result = subprocess.run([sys.executable, '-B', *replay], capture_output=True, text=True)
    assert result.returncode == code, result.stderr or replay[-1].read_text()
    report = json.loads(replay[-1].read_text())
    assert report['verdict'] == ('pass', 'fail', 'not_evaluated')[code], report
    assert reason in report['reason'], report
    return report


def test_complete(replay):
    path = replay[2] / 'candidate/summary.json'
    summary = json.loads(path.read_text())
    summary['P3-A'].update(seconds=10, rss_kib=200)
    path.write_text(json.dumps(summary))
    trace = replay[2] / 'candidate/P3-A-windows.csv.gz'
    trace.write_bytes(gzip.compress(gzip.decompress(trace.read_bytes()).replace(b',0.6,', b',0.60,')))
    report = verdict(replay, 0)
    assert len(report['groups']) == 8
    assert report['groups']['P1-B']['directed'] == 2468
    assert report['upright_records'] == 4300
    assert report['production_accepted'] == 0


@pytest.mark.parametrize('field', ['window', 'headings_deg', 'production_reason', 'order', 'shortlist', 'selection'])
def test_rank_drift(replay, field):
    path = replay[2] / 'candidate/P3-A-rank.json'
    data = json.loads(path.read_text())
    rows = data['ranked']
    if field == 'window':
        rows[0][field]['width'] += 1
    elif field == 'headings_deg':
        rows[0][field].reverse()
    elif field == 'production_reason':
        rows[0][field] = 'wrong'
    elif field == 'order':
        rows.reverse()
    elif field == 'selection':
        data[field]['source']['content_sha256'] = 'stale'
    else:
        data[field].reverse()
    path.write_text(json.dumps(data))
    verdict(replay, 1, 'P3-A rank')


def test_matching_production_acceptance_still_fails(replay):
    for run in replay[1:3]:
        path = run / 'candidate/P3-A-rank.json'
        data = json.loads(path.read_text())
        data['ranked'][0]['production_reason'] = None
        path.write_text(json.dumps(data))
        trace = run / 'candidate/P3-A-windows.csv.gz'
        raw = gzip.decompress(trace.read_bytes()).replace(b'False,unknown_above_floor', b'True,', 1)
        trace.write_bytes(gzip.compress(raw))
    verdict(replay, 1, 'P3-A production accepted')


def test_trace_change(replay):
    path = replay[2] / 'candidate/P3-A-windows.csv.gz'
    path.write_bytes(gzip.compress(gzip.decompress(path.read_bytes()).replace(b',0.6,', b',0.7,', 1)))
    verdict(replay, 1, 'coverage')


def test_mask_change(replay):
    np.savez(replay[2] / 'candidate/P3-masks.npz', band=[False])
    verdict(replay, 1, 'P3-masks.npz band')


def test_input_change(replay):
    (replay[2] / 'input/map.checkpoint').write_bytes(b'broken')
    verdict(replay, 1, 'map.checkpoint digest')


def test_incomplete(replay):
    (replay[2] / 'candidate/comparison.csv').unlink()
    verdict(replay, 2, 'comparison.csv')
