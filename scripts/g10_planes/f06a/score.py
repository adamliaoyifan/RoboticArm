"""Independent R1948 scorer. Never imported by the placement code or replay worker."""
import csv
import gzip
import json
import math
from pathlib import Path
import sys

import numpy as np
from scipy.spatial import ConvexHull
import yaml
from luggage_description.container_geometry import contains_oriented_box, normalize_descriptor


def area_grid(mask, dx, dy):
    # Independent sliding sums with fractional edges instead of dense grid multiplication.
    result = mask.astype(float)
    for axis, length in ((1, dx), (0, dy)):
        cells = math.ceil(length)
        edges = np.ones(cells)
        edges[0] -= (cells - length) / 2
        edges[-1] -= (cells - length) / 2
        strips = np.lib.stride_tricks.sliding_window_view(result, cells, axis=axis)
        result = np.einsum('ijk,k->ij', strips, edges) / length
    return result


def margin(mask, dx, dy):
    y, x = np.where(mask)
    if len(x) == 0:
        return None
    corners = np.vstack([np.column_stack((x + a, y + b)) for a in (0, 1) for b in (0, 1)])
    clipped = np.clip(corners - np.array(mask.shape[::-1])/2, [-dx/2, -dy/2], [dx/2, dy/2])
    return -float(ConvexHull(clipped).equations[:, 2].max()) * .01


def blocks(root, archive, case, name, dims):
    original = np.fromfile(root / 'native.bin', 'u1').reshape(159, 197, 149)
    scene = np.load(archive / 'F05C/scene-final' / (case + '.npz'))
    blocked = (original == 3) | scene['closed'] | scene['added']
    if name in ('P1', 'P3'):
        return blocked
    with (archive / 'p3-red/paired.csv').open() as stream:
        selected = {(int(r['x']), int(r['y'])) for r in csv.DictReader(stream)
                    if name == 'stress47' or (750 <= float(r['static_depth_mm']) <= 770
                                              and 750 <= float(r['late_lidar_mm']) <= 770)}
    with (root / (name + '-delta.csv')).open() as stream:
        delta = [tuple(map(int, row)) for row in list(csv.reader(stream))[1:]]
    expected = {(x, y, k, 2, 1) for x, y in selected for k in range(77, 98) if original[k, y, x] == 2}
    assert len(delta) == len(expected) and set(delta) == expected
    # Rebuild only the changed columns from native runs. Slits <=4 cells cannot fit either box.
    for x, y in selected:
        stack = original[:, y, x].copy()
        stack[77:98][stack[77:98] == 2] = 1
        free = stack == 1
        free[:np.max(np.where(stack == 2)[0], initial=-1)+1] = False
        starts, stops = np.where(np.diff(np.r_[False, free, False]))[0].reshape(-1, 2).T
        blocked[:, y, x] = True
        if len(starts):
            i = np.argmax(stops - starts)
            if stops[i] - starts[i] >= math.ceil(dims[2] * 100):
                blocked[starts[i]:stops[i], y, x] = False
    return blocked


def check_case(root, archive, hull, key, report):
    name, case = key.split('-')
    data = json.loads((root / (key + '-rank.json')).read_text())
    dims = data['dimensions']
    assert data['reference'] == 1.29 and data['bottom'] == 1.3 and data['padding'] == .01
    blocked = blocks(root, archive, case, name, dims)
    plane = 'p1' if name == 'P1' else 'p3'
    masks = np.load(archive / 'F03B/live3/candidate/masks.npz')
    band = masks[plane + '_band_mask']
    holes = masks[plane + '_mask4']
    actual = np.load(root / (name + '-masks.npz'))
    assert np.array_equal(actual['band'], band) and np.array_equal(actual['holes'], holes)
    exact = band & (abs(actual['tops'] - 1.30) < 1e-9)
    with gzip.open(root / (key + '-windows.csv.gz'), 'rt') as stream:
        all_rows = list(csv.DictReader(stream))
        rows = {r['id']: r for r in all_rows}
        assert len(rows) == len(all_rows)
    assert len(rows) == {'A': 32244, 'B': 34128}[case]
    winners = set()
    initial = 0
    for rotation in (0, 1):
        width, depth = dims[:2] if not rotation else dims[1::-1]
        dx, dy = width * 100, depth * 100
        w, h = math.ceil(dx), math.ceil(dy)
        areas = area_grid(band | holes, dx, dy)
        measured = area_grid(band, dx, dy)
        for (y, x), coverage in np.ndenumerate(areas):
            identity = f'c{x:03}_{y:03}_f{rotation}_h0'
            row = rows.pop(identity)
            assert abs(float(row['coverage']) - coverage) < 1e-8
            assert abs(float(row['measured']) - measured[y, x]) < 1e-8
            if coverage < .50:
                assert row['reason'] == 'coverage'
                continue
            region = np.s_[y:y+h, x:x+w]
            cx, cy = (x + w/2)*.01 - .745, (y + h/2)*.01 - .985
            z = 1.30 + dims[2]/2
            legal = contains_oriented_box(hull, (cx, cy, z), (width, depth, dims[2]),
                                          margin=.01, floor_margin=0.)
            legal &= not blocked[77:98, y:y+h, x:x+w].any()
            if legal:
                initial += 1
                distance = margin(band[region], dx, dy)
                assert abs(distance - float(row['margin_m'])) <= 1e-6
                legal = distance > 0 and x > 0 and y > 0 and x+w < 149 and y+h < 197
            if legal:
                padded = (width+.02, depth+.02, dims[2])
                legal = not blocked[82:113, y-1:y+h+1, x-1:x+w+1].any()
                legal &= all(contains_oriented_box(hull, (cx, cy, z+lift), padded) for lift in (.05, .15))
            assert bool(legal) == (row['reason'] == ''), (key, identity, row)
            if legal:
                winners.add(identity)
                contact = margin(exact[region], dx, dy)
                if contact is not None:
                    assert abs(contact - float(row['contact_margin_m'])) <= 1e-6
    assert not rows
    ranked = data['ranked']
    assert len(winners) == len(ranked) and winners == {p['id'] for p in ranked}
    assert ranked == sorted(ranked, key=lambda p: (-p['margin_m'], -p['coverage'],
                           p['window']['y'], p['window']['x'], p['window']['angle']))
    counts = {str(yaw): sum(yaw in p['headings_deg'] for p in ranked) for yaw in range(0, 360, 90)}
    assert counts == report['counts'] == data['counts']
    if name == 'P3':
        with (archive / 'p3-first' / (case + '-only.csv')).open() as stream:
            reference = {r['id']: r for r in csv.DictReader(stream)}
        assert set(reference) == winners
        for p in ranked:
            r = reference[p['id']]
            assert abs(float(r['est']) - p['coverage']) <= 1e-8
            assert abs(float(r['measured_margin_mm']) - p['margin_m']*1000) <= .001
            assert abs(float(r['p3_contact_margin_mm']) - p['contact_margin_m']*1000) <= .001
        assert sum(p['contact_margin_m'] > 0 for p in ranked) == (1 if case == 'A' else 5)
        assert ranked[0]['id'] == ('c007_012_f1_h0' if case == 'A' else 'c011_004_f1_h0')
        for angle, expected in [('0', (219, 351)), ('90', (110, 279))]:
            total = sum(n for reason, n in report['reasons'].items()
                        if reason.startswith(angle+'/') and not reason.endswith('/coverage'))
            assert total == expected[case == 'B']
        assert initial == (9 if case == 'A' else 61)
    return winners


def score(root, archive):
    geometry = yaml.safe_load((root.parent / 'input/geometry.yaml').read_text())
    hull = normalize_descriptor(json.loads(geometry['descriptor_json']))
    summary = json.loads((root / 'summary.json').read_text())
    assert len(summary) == 8
    with (root / 'comparison.csv').open('w') as stream:
        writer = csv.writer(stream)
        writer.writerow(('case', '0', '90', '180', '270', 'unique', 'added', 'lost'))
        for case in 'AB':
            for name in ('P3', 'paired26', 'stress47', 'P1'):
                key = name + '-' + case
                row = summary[key]
                winners = check_case(root, archive, hull, key, row)
                if name == 'P3':
                    original = winners
                if name in ('paired26', 'stress47'):
                    assert row['collision_map'] != summary['P3-'+case]['collision_map']
                delta = () if name == 'P1' else (len(winners-original), len(original-winners))
                writer.writerow((key, *row['counts'].values(), len(winners), *delta))
                print(key, 'pass', len(winners), flush=True)


if __name__ == '__main__':
    score(Path(sys.argv[1]), Path(sys.argv[2]))
