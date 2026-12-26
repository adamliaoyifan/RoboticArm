"""Controlled S1 -> S2 boundary on the frozen S0 cuboid, with no ROS services."""
from dataclasses import asdict, replace
import json
import os
from pathlib import Path
import time

import pytest

from g10_planes.elevation.held_fixture import (
    INNER, build_observer, camera_frame, empty_map, fixture_calibration, integrate, observe_plate)
from g10_planes.elevation.support.fixtures import controlled_body, controlled_load
from g10_planes.elevation.support.measured import evaluate_measured
from g10_planes.integration.support.workload import sizes
from luggage_mapping.height_evidence import build_height_evidence
from luggage_mapping.height_rays import ErrorBudget
from luggage_packing.held_support import Scenario


Z = .25975
SINGLE = (-.20, -.38, .56, .14)
STRIP = (0., -.24, .42, .24)
PAIR = ((-.02, -.42, .42, -.16), (-.02, -.08, .42, .18))


def _pair(path, binary):
    # Render the two plates with a shared camera window. Tag visible pixels
    # by the two independent fixture IDs separated by the centre of the seam.
    initial = empty_map(INNER)
    calibration = replace(fixture_calibration(.2, -.12, Z+.75),
                          errors=ErrorBudget(0., 0., 0., .0005, 0.))
    frames = []
    for i, t in enumerate((100_000_000, 200_000_000, 300_000_000)):
        eye = calibration.stations[i % 2][1]
        f = camera_frame(initial.source, eye, t, [(*b, Z) for b in PAIR])
        f['instance_ids'] = ['A' if y > 0 else 'B' for _, y, _ in f['points_m']]
        frames.append(f)
    (snapshot, inputs), = integrate(path, binary, initial, [frames])
    return snapshot, build_height_evidence(snapshot, calibration=calibration, **inputs)


def _request(name, center, bases):
    wdh = sizes()[name]
    footprint = wdh[:2] if name == 'standard' else (wdh[1], wdh[0])
    return dict(center_xy_container=center, footprint=footprint, bottom_z_container=.26,
                size_wdh=wdh, load=controlled_load(wdh), scenarios=(Scenario(),),
                bodies=tuple(controlled_body(i, b) for i, b in zip(('A', 'B'), bases)))


@pytest.fixture(scope='module')
def trials(tmp_path_factory):
    root = (Path(os.environ['CONTACT_OUT']) if 'CONTACT_OUT' in os.environ
            else tmp_path_factory.mktemp('contact')/'run')
    root.mkdir()
    binary = os.environ.get('S1_OBSERVER') or build_observer(root/'observe_windows')
    single, strip = [observe_plate(root/name, binary, bounds_xy_container=bounds, z_container=Z,
                                   instance_id='A', absolute_error_m=.0005)
                     for name, bounds in (('single', SINGLE), ('strip', STRIP))]
    pair = _pair(root/'pair', binary)
    for name, (_, e) in zip(('single', 'strip', 'pair'), (single, strip, pair)):
        (root/name/'evidence.json').write_text(json.dumps(e, default=asdict))
    return root, {'single': (*single, _request('standard', (.18, -.12), [SINGLE])),
                  'strip': (*strip, _request('standard', (.21, 0.), [STRIP])),
                  'pair': (*pair, _request('carryon', (.2, -.12), PAIR))}


def _voxel(snapshot, x, y, z, state, source):
    volume = snapshot.volume
    nx, ny, _ = volume.dimensions_xyz
    i = x+nx*(y+ny*z)
    states, sources = bytearray(volume.states), bytearray(volume.evidence_sources)
    states[i], sources[i] = state, source
    return replace(snapshot, volume=replace(volume, states=bytes(states), evidence_sources=bytes(sources)))


def _mutation(name, snapshot, evidence, request):
    if name == 'area59':
        request = dict(request, center_xy_container=(.21, .0225))
    if name == 'capacity':
        left, right = request['bodies']
        request = dict(request, bodies=(left, replace(right, remaining_n=15.)))
    if name == 'wrong_body':
        request = dict(request, bodies=(request['bodies'][0],))
    if name == 'wrong_size':
        request = dict(request, size_wdh=sizes()['standard'])
    if name == 'wrong_calibration':
        evidence = replace(evidence, calibration_digest='0'*64)
    if name == 'other_revision':
        evidence = replace(evidence, source=replace(evidence.source, observed_revision=2))
    if name == 'unseen_below':
        snapshot = _voxel(snapshot, 40, 20, 11, 0, 0)
    if name == 'guard_unknown':
        snapshot = _voxel(snapshot, 40, 24, 12, 0, 0)
    if name == 'unverified_free':
        snapshot = _voxel(snapshot, 40, 24, 12, 1, 0)
    if name == 'obstacle':
        snapshot = _voxel(snapshot, 40, 24, 13, 2, 1)
    if name in ('stale', 'conflict', 'unqualified', 'missing_layer'):
        layer = next(l for l in evidence.layers if (l.x, l.y) == (40, 20))
        others = tuple(l for l in evidence.layers if l is not layer)
        changed = {'stale': (replace(layer, latest_stamp_ns=1),),
                   'conflict': (layer, replace(layer, z_container=.3)),
                   'unqualified': (replace(layer, qualified=False),),
                   'missing_layer': ()}[name]
        evidence = replace(evidence, layers=others+changed)
    return snapshot, evidence, request


# Expected area fractions come from the continuous fixture drawings.
CASES = {
    'single': ('single', 'proved', 1.),
    'area60': ('strip', 'proved', .6),
    'area59': ('strip', 'rejected', .59),
    'pair': ('pair', 'proved', 1-.08/.55),
    'unseen_below': ('pair', 'proved', 1-.08/.55),
    'guard_unknown': ('pair', 'missing', None),
    'unverified_free': ('pair', 'missing', None),
    'obstacle': ('pair', 'rejected', None),
    'capacity': ('pair', 'rejected', None),
    **{k: ('pair', 'missing', None) for k in (
        'wrong_body', 'wrong_size', 'wrong_calibration', 'other_revision',
        'stale', 'conflict', 'unqualified', 'missing_layer')},
}


def test_measured(trials):
    root, requests = trials
    (root/'truth.json').write_text(json.dumps(CASES))
    cases = {k: _mutation(k, *requests[v[0]]) for k, v in CASES.items()}
    for name, (_, _, request) in cases.items():
        (root/(name+'.json')).write_text(json.dumps(request, default=asdict))
    rounds = 6 if os.environ.get('CONTACT_SCORE') == '1' else 1
    with (root/'trace.jsonl').open('x') as trace:
        for i in range(rounds):
            for name in list(CASES)[::-1 if i % 2 else 1]:
                snapshot, evidence, request = cases[name]
                origin, expected, ratio = CASES[name]
                start = time.monotonic_ns()
                result = evaluate_measured(snapshot, evidence, **request)
                stop = time.monotonic_ns()
                ms = (stop-start)/1e6
                trace.write(json.dumps(dict(case=name, iteration=i, fixture=origin, start_ns=start,
                                            end_ns=stop, ms=ms, response=result))+'\n')
                trace.flush()
                assert result['verdict'] == expected, (name, result['reasons'])
                assert ms <= 250., (name, ms)
                if ratio is not None:
                    assert result['support_ratio'] == pytest.approx(ratio, abs=1e-12), name
                if name == 'pair':
                    assert result['cell_counts']['hole'] == 80
                    for side in ('A', 'B'):
                        assert result['scenarios'][0]['reactions_n'][side] == pytest.approx(
                            [39.2434948125]*2)
