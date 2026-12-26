"""Compare the same ordered requests before and after held release screening."""
from collections import Counter
import csv
from dataclasses import asdict, replace
import gzip
import json
import os
from pathlib import Path
from time import monotonic_ns

import numpy as np
import pytest

from g10_planes.elevation.entry_fixtures import survey_snapshot
from g10_planes.integration.support.entry_export import field_robot
from g10_planes.integration.support.entry_reach import ReachModel, release_reach
from g10_planes.integration.support.held_scene import WORLD, known_geometry, s20_model
from g10_planes.integration.support.r1948 import _save_grid
from g10_planes.integration.support.selection import ReleaseScreen, empty_map, select
from g10_planes.integration.support.workload import DIRECTIONS, INNER, sizes
from luggage_description.placement_rotation import placement_rotation
from luggage_packing.horizontal_contact_support import HorizontalContactSupport
from luggage_packing.placement_volume_query import KnownFreeVolume
from luggage_packing.selected_pose_admission import SelectedPoseAdmission
from luggage_planning.motion.offline_ik import Urdf
from luggage_planning.placement_prior.contracts import Transform


FROZEN = pytest.mark.skipif('ENTRY_OUT' not in os.environ, reason='requires the frozen S5 inputs')
WDH = sizes()['carryon']
IDENTITY = Transform((0., 0., 0.), (0., 0., 0., 1.))


def _attachment(wdh):
    g = known_geometry(wdh)
    return Transform(g.t_tool_box_translation, g.t_tool_box_quaternion_xyzw)


def _save(path, obj):
    with path.open('x') as stream:
        json.dump(obj, stream, allow_nan=False)
    return json.loads(path.read_bytes())


def test_scope_and_unknowns():
    snapshot = empty_map((.64, .48, .5))
    model = ReachModel(np.zeros(3), .01, np.zeros(3), np.array([0., 0., 1.]), 0.)
    screen = ReleaseScreen(model, IDENTITY, _attachment(WDH))
    opts = dict(pose_id='WDH', yaw_deg=0, geometry=known_geometry(WDH))
    targets = select(snapshot, WDH, **opts)
    assert targets
    detail = {}
    with screen.catalog(snapshot, WDH):
        assert select(snapshot, WDH, diagnostics=detail, **opts) == []
        assert select(replace(snapshot), WDH, **opts) == targets
    assert select(snapshot, WDH, **opts) == targets
    record, = screen.records
    assert record['raw'] == record['skipped'] > 0
    assert record['support_calls'] == record['volume_calls'] == 0
    assert detail['reason'] == 'PLACE_CANDIDATE_EXHAUSTED'
    for unknown in (replace(screen, model=None), replace(screen, world_from_container=None),
                    replace(screen, tcp_from_box=IDENTITY)):
        assert select(snapshot, WDH, screen=unknown, **opts) == targets
        assert unknown.records[0]['skipped'] == 0


def test_mixed_heading_retains_the_whole_window():
    snapshot = empty_map((.64, .64, .5))
    model = ReachModel(np.array([.4, 0., .175]), .3, np.zeros(3), np.array([0., 0., 1.]), 0.)
    offset = Transform((.4, 0., 0.), IDENTITY.quaternion_xyzw)
    screen = ReleaseScreen(model, IDENTITY, offset)
    select(snapshot, WDH, pose_id='WDH', yaw_deg=0, screen=screen)
    select(snapshot, WDH, pose_id='WDH', yaw_deg=180, screen=screen)
    select(snapshot, WDH, pose_id='auto', yaw_deg=None, screen=screen)
    first, reverse, auto = screen.records
    assert first['skipped'] == first['raw'] > 0 and not reverse['skipped']
    assert all('_f0_' not in key for key in auto['excluded_ids'])


@FROZEN
def test_archived_paths():
    root = Path(os.environ['survey']).parent
    empty = empty_map(INNER)
    model = ReachModel.from_urdf(Urdf(s20_model()[0]))
    paths = []
    with (root/'controlled.csv').open() as stream:
        for row in csv.DictReader(stream):
            if row['planned'] != 'True':
                continue
            folder = root/row['evidence']
            header = json.loads((folder/'initial.json').read_bytes())
            path = json.loads((folder/'path.json').read_bytes())
            wdh = sizes()[row['name']]
            target = Transform(**path['target'])
            attachment = _attachment(wdh)
            assert Transform(**header['box_from_tcp']) == attachment.inverse()
            assert tuple(header['wdh']) == wdh and len(path['legs']) == 3
            rotation = placement_rotation(target.quaternion_xyzw)
            reach = release_reach(model, WORLD, rotation, wdh, attachment, [target.translation],
                                  position_tolerance_m=.002, orientation_tolerance_rad=.02)
            assert reach.reason[0] == 'undetermined'
            item = dict(label=row['label'], digest=path['digest'], target=path['target'],
                        source=header['map']['content_sha256'], complete=row['complete'] == 'True',
                        gap_m=reach.gap_m[0])
            if row['scenario'] in ('direct', 'side', 'shift', 'turn'):
                screen = ReleaseScreen(model, WORLD, attachment)
                with screen.catalog(empty, wdh):
                    targets = select(empty, wdh, pose_id=row['pose'], geometry=known_geometry(wdh),
                                     yaw_deg=int(row['yaw']) if row['yaw'] else None)
                assert target in targets
                item.update(screen=screen.records[0], rank=targets.index(target)+1)
                assert item['rank'] == int(row['attempted'])
            paths.append(item)
    saved = _save(Path(os.environ['ENTRY_OUT'])/'paths.json', paths)
    assert len(saved) == 39 and sum(x['complete'] for x in saved) == 38
    assert sum('screen' in x for x in saved) == 25


def _observe(monkeypatch):
    calls = Counter()

    def measure(owner, method, key):
        original = getattr(owner, method)

        def observed(*args, **kwargs):
            calls[key] += 1
            return original(*args, **kwargs)

        monkeypatch.setattr(owner, method, observed)

    measure(HorizontalContactSupport, 'evaluate', 'support_calls')
    measure(HorizontalContactSupport, '_evaluate', 'support_cache_misses')
    measure(KnownFreeVolume, '__call__', 'volume_calls')
    measure(KnownFreeVolume, 'oriented_box', 'volume_calls')
    return calls


@FROZEN
def test_field_windows_and_witnesses(monkeypatch):
    root = Path(os.environ['survey'])
    out = Path(os.environ['ENTRY_OUT'])/'search'
    out.mkdir()
    snapshot = survey_snapshot(root)
    meta = json.loads((root/'source.json').read_bytes())
    robot = field_robot(Path(meta['path'])/'scene.yaml')
    witnesses = json.loads((Path(os.environ['CE'])/'reach_near.json').read_bytes())['poses']
    requests = list(map(json.loads, (root/'carryon/requests.jsonl').read_text().splitlines()))
    calls = _observe(monkeypatch)
    floor = []
    validate = SelectedPoseAdmission.__call__

    def audit_probes(admission, candidate):
        if 'candidate_id' not in candidate:
            floor.append(candidate['center_container'])
        return validate(admission, candidate)

    monkeypatch.setattr(SelectedPoseAdmission, '__call__', audit_probes)
    kept = []
    for (pose, yaw), expected in zip(DIRECTIONS, requests[:-1], strict=True):
        assert (pose, yaw) == (expected['pose_id'], expected['yaw_deg'])
        key = f'{pose}-{yaw}'
        with gzip.open(root/expected['grid'], 'rt') as stream:
            original = list(csv.reader(stream))[1:]
        results = {}
        for mode in ('original', 'record', 'enabled'):
            screen = None if mode == 'original' else ReleaseScreen(
                *robot, _attachment(WDH), enabled=mode == 'enabled')
            detail, rows = {}, []
            calls.clear()
            floor.clear()
            begin = monotonic_ns()
            targets = select(snapshot, WDH, pose_id=pose, yaw_deg=yaw, geometry=known_geometry(WDH),
                             diagnostics=detail, screen=screen, on_candidates=rows.extend)
            elapsed = monotonic_ns() - begin
            grid = out/f'{key}-{mode}.csv.gz'
            _save_grid(grid, rows)
            trace = screen.records[0] if screen else None
            results[mode] = _save(out/f'{key}-{mode}.json', dict(
                elapsed_ns=elapsed, screen=trace, actual=dict(calls), diagnostics=detail,
                targets=[asdict(t) for t in targets], motion_calls=0))
            assert not targets and detail['reason'] == expected['diagnostics']['reason']
            if mode == 'original':
                probes = floor.copy()
            if trace:
                batches = trace['floor_probes']
                assert [c for b in batches for c in b['centers_container']] == probes
                expected_probes = [c for b in batches for i, c in enumerate(b['centers_container'])
                                   if mode == 'record' or i not in b['excluded']]
                assert floor == expected_probes
                if mode == 'enabled' and key == 'WDH-0':
                    assert len(probes) == 89 and not floor
                if mode == 'enabled' and key == 'HWD-270':
                    assert len(probes) == 2552 and len(floor) == 1035
                assert trace['raw'] == trace['skipped'] + trace['enumerated'] == len(original)
                assert all(trace[k] == calls[k] for k in ('support_calls', 'volume_calls'))
            removed = set(trace['excluded_ids']) if mode == 'enabled' else set()
            with gzip.open(grid, 'rt') as stream:
                current = list(csv.reader(stream))[1:]
            assert current == [r for r in original if r[0] not in removed]
        assert results['original']['actual'] == results['record']['actual']
        assert results['record']['screen']['excluded_ids'] == trace['excluded_ids']
        assert calls['support_cache_misses'] < results['original']['actual']['support_cache_misses']
        for name, witness in witnesses.items():
            if name.split()[0] == key and 'q' in witness:
                assert any(np.allclose(np.array(row[2:5], float)*1000, witness['center_mm'],
                                       rtol=0, atol=1e-6) for row in current)
                kept.append(name)
    assert len(_save(out/'kept.json', kept)) == 7


@pytest.mark.parametrize('lever, upper', [(0., .1735), (.20, .371)])
def test_near_boundary_includes_tcp_errors(lever, upper):
    snapshot = empty_map((.64, .48, .5))
    model = ReachModel(np.zeros(3), upper, np.array([0., 0., lever]), np.array([0., 0., 1.]), 0.)
    screen = ReleaseScreen(model, IDENTITY, IDENTITY)
    rows = []
    select(snapshot, WDH, pose_id='WDH', yaw_deg=0, screen=screen, on_candidates=rows.extend)
    assert 0 < screen.records[0]['skipped'] < screen.records[0]['raw']
    assert any(abs(row['center_container'][0]) < .011 and abs(row['center_container'][1]) < .011
               for row in rows)


def test_known_floor_and_real_query_counts(monkeypatch):
    snapshot = empty_map(INNER)
    model = ReachModel.from_urdf(Urdf(s20_model()[0]))
    screen = ReleaseScreen(model, WORLD, _attachment(WDH))
    calls = _observe(monkeypatch)
    for pose, yaw in [('WDH', 0), ('HWD', 270)]:
        detail = {}
        calls.clear()
        targets = select(snapshot, WDH, pose_id=pose, yaw_deg=yaw, screen=screen,
                         geometry=known_geometry(WDH), diagnostics=detail)
        assert all(screen.records[-1][k] == calls[k] for k in ('support_calls', 'volume_calls'))
        if pose == 'WDH':
            assert len(targets) == 8 and calls['volume_calls'] > 0
        else:
            assert not targets and detail['reason'] == 'PLACE_CANDIDATE_EXHAUSTED'
