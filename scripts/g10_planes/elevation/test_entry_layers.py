"""E2 control matrix, real native S1 camera path and the two frozen entry windows."""
from dataclasses import asdict, replace
from hashlib import sha256
import json
import os
from pathlib import Path
import time

import numpy as np
import pytest

from g10_planes.elevation.entry_fixtures import (
    control, control_heights, control_snapshot, survey_snapshot,
)
from g10_planes.elevation.entry_layers import entry_window, propose_layers
from g10_planes.elevation.held_fixture import (
    INNER, build_observer, camera_frame, empty_map, fixture_calibration, integrate,
)
from g10_planes.integration.support.visual.export import load_grid
from g10_planes.integration.support.workload import sizes
from luggage_mapping.height_evidence import build_height_evidence
from luggage_mapping.surface import freeze


CONTROLS = ('flat', 'step10', 'step20', 'step30', 'step40', 'bump', 'gap', 'pair', 'slope')
AREAS_CM2 = {'WDH-0': (332, 1137, 1576, 1674, 1717), 'WHD-180': (287, 966, 1233, 1269, 1290)}


@pytest.fixture(scope='module')
def output(tmp_path_factory):
    root = Path(os.environ['ENTRY_OUT']) if 'ENTRY_OUT' in os.environ else tmp_path_factory.mktemp('entry')
    directory = root / 'layers'
    directory.mkdir()
    return directory


def record_index(directory, index, elapsed_s):
    data = dict(source=asdict(index.source), calibration_digest=index.calibration_digest,
                origin_xy_container=index.origin_xy_container, resolution_m=index.resolution_m,
                layers=[asdict(layer) for layer in index.layers], elapsed_s=elapsed_s)
    (directory / 'layers.json').write_bytes(freeze(data))
    np.savez_compressed(directory / 'columns.npz', native=index.native_top_z_container,
                        raw_high=index.raw_high_z_container, unresolved=index.unresolved,
                        conflict=index.conflict)
    with np.load(directory / 'columns.npz') as saved:
        np.testing.assert_array_equal(saved['raw_high'], index.raw_high_z_container)
    stored = json.loads((directory / 'layers.json').read_bytes())
    for i, layer in enumerate(stored['layers']):
        assert layer['layer_id'] == i
        assert len(layer['residual_m']) == len(layer['cells_xy'])
        assert all(i in index.by_xy[tuple(p)] for p in layer['cells_xy'])
    assert elapsed_s <= 10.


def record_window(directory, window, *, truth=None):
    """Report mixed height and missed high cells only where independent truth exists."""
    summary = dict(origin_xy_cell=window.origin_xy_cell, layer_ids=window.layer_ids,
                   unknown=int(window.unknown.sum()), above_bottom=int(window.above_bottom.sum()),
                   unresolved=int(window.unresolved.sum()), bands={})
    for mm, mask in window.masks.items():
        item = dict(nominated=int(mask.sum()), area_m2=window.areas_m2[mm],
                    unresolved=int(window.unresolved[mask].sum()), mixed_height='not_evaluated',
                    missed_high='not_evaluated')
        if truth is not None:
            high = truth == np.nanmax(truth)
            item['mixed_height'] = int((mask & ~high).sum()) if (mask & high).any() else 0
            item['missed_high'] = int((~mask & high).sum())
        summary['bands'][mm] = item
    (directory / 'bands.json').write_bytes(freeze(summary))
    np.savez_compressed(directory / 'bands.npz', **{str(k): m for k, m in window.masks.items()})
    with np.load(directory / 'bands.npz') as saved:
        for k, mask in window.masks.items():
            np.testing.assert_array_equal(saved[str(k)], mask)


@pytest.mark.parametrize('name', CONTROLS)
@pytest.mark.parametrize('noisy', (False, True), ids=('exact', 'perturbed'))
def test_grid(output, name, noisy):
    directory = output / (name + ('-perturbed' if noisy else '-exact'))
    directory.mkdir()
    truth, views = control(name, noisy)
    np.save(directory / 'truth.npy', truth)
    np.save(directory / 'observations.npy', views)
    snapshot = control_snapshot(views)
    (directory / 'native.bin').write_bytes(snapshot.volume.states)
    kwargs = dict(paired=name == 'pair', error_m=.010 if noisy else 0.)
    heights = control_heights(snapshot, views, **kwargs)
    start = time.monotonic()
    index = propose_layers(snapshot, heights)
    record_index(directory, index, time.monotonic() - start)
    window = entry_window(index, center_xy_container=(0., 0.), footprint=(.55, .40),
                          bottom_z_container=float(np.nanmax(index.native_top_z_container)))
    record_window(directory, window, truth=truth)
    replay = control_heights(snapshot, views, repeats=3, **kwargs)
    assert propose_layers(snapshot, replay).layers == index.layers
    assert set(index.by_xy) == {(x, y) for y, x in zip(*np.nonzero(np.isfinite(truth)))}
    assert all(not mask[np.isnan(truth)].any() for mask in window.masks.values())
    assert all(layer.min_views == 3 for layer in index.layers)
    assert not np.any(index.raw_high_z_container < np.max(views, axis=0) - 1e-9)
    for layer in index.layers:
        x, y = np.array(layer.cells_xy).T
        if np.ptp(truth[y, x]) > 0:
            assert layer.reasons and index.unresolved[y, x].all()
        z = np.array([heights.layers[i].z_container for i in layer.s1_indices])
        xyz = np.column_stack(((x-27)*.01, (y-19.5)*.01, z))
        residual = (xyz - layer.center_container) @ layer.normal / layer.normal[2]
        np.testing.assert_allclose(layer.residual_m, residual, atol=1e-9)
    largest = max(index.layers, key=lambda layer: len(layer.cells_xy))
    if name == 'flat':
        lo, hi = largest.bottom_z_range_container
        assert lo - 1e-9 <= .770 <= hi + 1e-9
        assert abs(largest.center_container[2] - .770) <= .001
        if noisy:
            assert largest.reasons
        else:
            assert len(index.layers) == 1 and not largest.reasons
            assert largest.normal == (0., 0., 1.)
    elif name == 'bump':
        peak, = index.by_xy[27, 20]
        assert index.raw_high_z_container[20, 27] >= .79 - 1e-9
        assert len(index.layers[peak].cells_xy) == 1 or index.unresolved[20, 27]
    elif name == 'pair':
        assert {layer.instance_id for layer in index.layers} == {'A', 'B'}
        assert all(len({x < 27 for x, _ in layer.cells_xy}) == 1 for layer in index.layers)
    elif name == 'slope':
        assert largest.reasons and largest.normal[0] < 0
        if not noisy:
            assert -largest.normal[0] / largest.normal[2] == pytest.approx(.020 / .54)
    if not noisy and name.startswith('step'):
        assert len(index.layers) == 2
        assert all((x, y) in index.layers[index.by_xy[x, y][0]].boundary_xy
                   for x in range(55) for y in (19, 20))
        assert sorted(l.center_container[2] for l in index.layers) == pytest.approx(
            [.770 - int(name[4:])/1000, .770], abs=.001)
    if not noisy and name in ('gap', 'pair', 'bump'):
        assert len(index.layers) == 2


def test_s1_native_camera(output):
    directory = output / 'native-camera'
    directory.mkdir()
    binary = build_observer(directory / 'observe_windows')
    initial = empty_map(INNER)
    calibration = fixture_calibration()
    frames = [camera_frame(initial.source, calibration.stations[i % 2][1], i+1,
                           [(-.12, -.12, .12, .12, .255)]) for i in range(3)]
    for frame in frames:
        frame['instance_ids'] = ['A'] * len(frame['points_m'])
    (snapshot, inputs), = integrate(directory / 'observer', binary, initial, [frames])
    (directory / 'calibration.json').write_bytes(freeze(asdict(calibration)))
    heights = build_height_evidence(snapshot, calibration=calibration, **inputs)
    before = freeze(asdict(heights))
    (directory / 's1.json').write_bytes(before)
    start = time.monotonic()
    index = propose_layers(snapshot, heights, lower_thickness_m={'A': .120})
    record_index(directory, index, time.monotonic() - start)
    assert freeze(asdict(heights)) == before
    assert index.calibration_digest == calibration.digest
    assert index.source == snapshot.source
    assert sorted(i for layer in index.layers for i in layer.s1_indices) == list(range(len(heights.layers)))
    assert any(layer.instance_id == 'A' and abs(layer.center_container[2] - .255) < .001
               and layer.min_views == 2 for layer in index.layers)
    with pytest.raises(ValueError, match='S1_SOURCE_MISMATCH'):
        propose_layers(snapshot, replace(heights, source=initial.source))
    with pytest.raises(ValueError, match='INVALID_LOWER_THICKNESS'):
        propose_layers(snapshot, heights, lower_thickness_m={'A': -1})
    first = heights.layers[0]
    extra = replace(first, z_container=.3, low_z_container=.299, high_z_container=.301,
                    raw_high_z_container=.3)
    disputed = propose_layers(snapshot, replace(heights, layers=(*heights.layers, extra)))
    assert len(disputed.by_xy[first.x, first.y]) == 2
    assert disputed.conflict[first.y, first.x] and disputed.unresolved[first.y, first.x]
    assert disputed.raw_high_z_container[first.y, first.x] == .3


def test_r1948(output):
    if 'ENTRY_OUT' not in os.environ and 'survey' not in os.environ:
        pytest.skip('R1948 archive requires the G7 offline environment')
    survey = Path(os.environ['survey'])
    near = Path(os.environ['CE']) / 'near.json'
    assert sha256(near.read_bytes()).hexdigest() == '3e19cf7d9cf6182a115b7b1fb6bc5b2de56c2fdd32416bbae7be0324dd6c852b'
    snapshot = survey_snapshot(survey)
    start = time.monotonic()
    index = propose_layers(snapshot)
    directory = output / 'R1948'
    directory.mkdir()
    record_index(directory, index, time.monotonic() - start)
    # ObserverVolume stores inactive voxels separately from the state byte.
    states = np.frombuffer(snapshot.volume.states, np.uint8)
    restored = np.where(snapshot.volume.active, states, np.uint8(3)).tobytes()
    raw = (survey / 'native.bin').read_bytes()
    assert sha256(restored).digest() == sha256(raw).digest()
    baseline, _ = load_grid(raw)
    expected = np.where((baseline > 0) & (baseline != 255),
                        np.minimum(.530 + .01*baseline, 2.117), np.nan)
    np.testing.assert_allclose(index.native_top_z_container, expected, atol=1e-9)
    np.testing.assert_allclose(index.raw_high_z_container, expected, atol=1e-9)
    assert index.calibration_digest is None and index.unresolved.all()
    assert all('OCC_ONLY' in layer.reasons and not layer.s1_indices for layer in index.layers)
    dims = dict(zip('WDH', sizes()['carryon']))
    for direction, areas in AREAS_CM2.items():
        row = json.loads(near.read_bytes())[direction]['selected']
        folder = directory / direction
        folder.mkdir()
        center = np.array(row['center_mm']) / 1000.
        bottom = .530 + row['bottom_above_floor_mm'] / 1000
        window = entry_window(index, center_xy_container=center[:2],
                              footprint=tuple(dims[a] for a in direction[:2]),
                              bottom_z_container=bottom)
        record_window(folder, window)
        assert window.layer_ids and window.unresolved.all() and not window.above_bottom.any()
        assert window.unknown.sum() == row['unknown_columns']
        assert [round(1e4*v, 8) for v in window.areas_m2.values()] == list(areas)
        x, y = window.origin_xy_cell
        assert row['id'].startswith(f'c{x:03d}_{y:03d}_')
        h, w = window.unknown.shape
        top_cm = baseline[y:y+h, x:x+w].astype(int)
        for mm, mask in window.masks.items():
            np.testing.assert_array_equal(mask, (top_cm <= 77) & (top_cm >= 77 - mm//10))
    (directory / 'field.json').write_bytes(freeze(dict(
        required_windows=36, measured_windows=0, calibration='not_evaluated',
        bandwidth='not_evaluated', contact='not_evaluated', reason='NO_INDEPENDENT_FIELD_HOLDOUT')))


def test_thin_lower_body_and_positive_overlap():
    _, views = control('slope', False)
    snapshot = control_snapshot(views)
    heights = control_heights(snapshot, views, paired=False, error_m=0.)
    split = propose_layers(snapshot, heights, lower_thickness_m={'A': .010})
    assert len(split.layers) > 1
    for layer in split.layers:
        assert np.ptp([heights.layers[i].z_container for i in layer.s1_indices]) <= .005 + 1e-9
    # Half-overlapped edge cells count only for the clipped area. Columns
    # higher than the chosen bottom stay excluded even at the widest band.
    part = entry_window(split, center_xy_container=(0., 0.), footprint=(.02, .02),
                        bottom_z_container=.770)
    assert part.areas_m2[40] == pytest.approx(.02*.02)
    with pytest.raises(ValueError, match='INVALID_FOOTPRINT'):
        entry_window(split, center_xy_container=(0.,), footprint=(.02, .02), bottom_z_container=.77)
    lower = entry_window(split, center_xy_container=(0., 0.), footprint=(.55, .40),
                         bottom_z_container=.760)
    assert lower.above_bottom.any() and not lower.masks[40][lower.above_bottom].any()
