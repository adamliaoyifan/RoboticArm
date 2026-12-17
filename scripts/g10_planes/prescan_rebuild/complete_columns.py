"""Build offline R1948 column evidence for the upright P3 quarter turns."""
import argparse
import csv
from hashlib import sha256
import io
import json
import math
from pathlib import Path

import numpy as np

from interval import FREE, UNKNOWN, OCCUPIED, project

# R1948 native cells in [z,y,x]. Both measured boxes span 21 layers above 770 mm.
SHAPE = (159, 197, 149)
CELL_M = .01
BOTTOM, STOP = 77, 98
INPUTS = Path(__file__).with_name('inputs.sha256')


def read_inputs(replay, livox):
    files = {}
    for line in INPUTS.read_text().splitlines():
        digest, name = line.split()
        path = livox if name == 'p3.npz' else replay / name
        data = path.read_bytes()
        if sha256(data).hexdigest() != digest:
            raise ValueError(f'R1948 input mismatch: {name}')
        files[name] = data
    return files


def diagnostic_copy(original, delta):
    grid = original.copy()
    for row in csv.DictReader(io.StringIO(delta.decode())):
        index = tuple(int(row[k]) for k in ('z', 'y', 'x'))
        if grid[index] != OCCUPIED or (row['before'], row['after']) != ('2', '1'):
            raise ValueError('D47 delta mismatch')
        grid[index] = FREE
    return grid


def footprint(record):
    """Clip edge cells to the continuous DWH footprint, including partial cells."""
    width, depth, height = record['nominal_dimensions_wdh']
    if (not math.isclose(record['bottom_z_floor_relative_container_m'], BOTTOM * CELL_M)
            or record['resolution_m'] != CELL_M or BOTTOM + math.ceil(height / CELL_M) != STOP):
        raise ValueError('target outside the pinned R1948 interval')
    axes = []
    for center, origin, length, size in zip(record['center_container'][:2],
            record['grid_origin_xy_container'], (depth, width), (SHAPE[2], SHAPE[1]), strict=True):
        low = (center - origin - length / 2) / CELL_M
        high = (center - origin + length / 2) / CELL_M
        first, end = math.floor(low + 1e-9), math.ceil(high - 1e-9)
        if first < 0 or end > size:
            raise ValueError('footprint outside grid')
        edges = np.arange(first, end + 1)
        axes.append((slice(first, end), np.diff(np.clip(edges, low, high)) / (high - low)))
    (x, dx), (y, dy) = axes
    return (y, x), np.outer(dy, dx)


def check_window(record, projection):
    region, area = footprint(record)
    contact = float(area[projection.contact[region]].sum())
    unknown = int(projection.unknown[region].sum())
    if unknown != record['unknown_columns'] or abs(contact - record['support_ratio']) > 1e-9:
        raise ValueError('projection disagrees with native support evidence')
    remaining = int(projection.unresolved[region].sum())
    return region, dict(case=record['case'], key=record['key'], yaw=record['yaw'],
        collision_map=record['collision_map'], unknown_columns=unknown,
        observed_noncontact=unknown - remaining, unresolved_columns=remaining,
        hypothetical_noncontact=int(projection.hypothetical_noncontact[region].sum()),
        body_unknown=int(projection.body_unknown[region].sum()),
        body_blocked=int(projection.body_blocked[region].sum()),
        contact_unknown=int(projection.contact_unknown[region].sum()),
        support_ratio=contact, insufficient_support=contact < record['min_support_ratio'] - 1e-9,
        production_reason=record['reason'], production_accepted=record['accepted'])


def column_rows(grid, original, projection, selected, heights):
    """Historical returns never change native state, height, or contact."""
    for y, x in zip(*np.nonzero(selected & projection.unknown)):
        column = grid[:, y, x]
        below = int((column[:BOTTOM] == UNKNOWN).sum())
        z = heights[y, x]
        state = 'missing'
        if np.isfinite(z):
            index = math.floor(z / CELL_M)
            if not 0 <= index < len(column):
                raise ValueError('Livox estimate outside native grid')
            state = ('unverified', 'free_conflict', 'occupied', 'inactive')[original[index, y, x]]
        yield dict(x=int(x), y=int(y), observed_noncontact=bool(projection.noncontact[y, x]),
                   hypothetical_noncontact=bool(projection.hypothetical_noncontact[y, x]),
                   unknown_below=below, unknown_above=int((column[STOP:] == UNKNOWN).sum()),
                   observed_free_from_m=float(projection.clear_from[y, x]*CELL_M),
                   livox_height_m=float(z) if np.isfinite(z) else None, livox_status=state)


def export_variant(path, name, grid, original, heights, files):
    projection = project(grid, BOTTOM, STOP, observed=original)
    selected = np.zeros(grid.shape[1:], dtype=bool)
    windows = []
    for box in 'AB':
        for yaw in (90, 270):
            for line in files[f'{name}-{box}-{yaw}.jsonl'].splitlines():
                record = json.loads(line)
                if record['screen'] is not None:
                    continue
                region, result = check_window(record, projection)
                selected[region] = True
                windows.append(result)
    columns = list(column_rows(grid, original, projection, selected, heights))
    path.mkdir()
    for filename, rows in [('windows', windows), ('columns', columns)]:
        with (path / (filename + '.jsonl')).open('x') as stream:
            for row in rows:
                print(json.dumps(row, allow_nan=False), file=stream)
    # Column masks apply only at these grid edges, never to other swept volumes.
    np.savez_compressed(path/'interval.npz', **vars(projection), selected=selected,
                        bottom=BOTTOM, stop=STOP, resolution_m=CELL_M,
                        collision_map=windows[0]['collision_map'], native_sha256=sha256(grid).hexdigest(),
                        observed_sha256=sha256(original).hexdigest())
    return dict(directed_targets=len(windows), unknown_columns=len(columns),
                grid_unknown=int(projection.unknown.sum()), grid_noncontact=int(projection.noncontact.sum()),
                targets_without_unresolved_columns=sum(w['unresolved_columns']==0 for w in windows),
                observed_noncontact=sum(c['observed_noncontact'] for c in columns),
                hypothetical_noncontact=sum(c['hypothetical_noncontact'] for c in columns),
                unresolved_columns=sum(not c['observed_noncontact'] for c in columns),
                livox_estimates=sum(c['livox_height_m'] is not None for c in columns),
                livox_conflicts=sum(c['livox_status']=='free_conflict' for c in columns),
                insufficient_support=sum(w['insufficient_support'] for w in windows),
                production_accepted=sum(w['production_accepted'] for w in windows))


def run(replay, livox, output):
    files = read_inputs(replay, livox)
    original = np.frombuffer(files['native.bin'], np.uint8).reshape(SHAPE)
    with np.load(io.BytesIO(files['p3.npz']), allow_pickle=False) as observations:
        heights = observations['height_m']
        if not np.array_equal(observations['occ_state']=='unknown', project(original, BOTTOM, STOP).unknown):
            raise ValueError('Livox archive uses a different source grid')
    output.mkdir()
    summary = dict(schema='offline_prescan_columns_v1', input_manifest=sha256(INPUTS.read_bytes()).hexdigest())
    summary['O'] = export_variant(output/'O', 'P3', original, original, heights, files)
    diagnostic = diagnostic_copy(original, files['stress47-delta.csv'])
    summary['D47'] = export_variant(output/'D47', 'stress47', diagnostic, original, heights, files)
    (output/'manifest.json').write_text(json.dumps(summary, indent=2)+'\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('replay', type=Path)
    parser.add_argument('livox', type=Path)
    parser.add_argument('output', type=Path)
    run(**vars(parser.parse_args()))
