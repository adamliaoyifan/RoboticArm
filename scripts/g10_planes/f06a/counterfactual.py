"""Isolated R1948 experiment. Only in-memory snapshots, never write a checkpoint."""
import csv
from hashlib import sha256
import json
from pathlib import Path

import numpy as np
from luggage_mapping.observer import ObserverConfiguration, assemble_snapshot

CHECKPOINT = '9ab8035ab74c6271e593d4842b56645c04dd5744cf943d809d7991a7711bad69'
PAIR_TABLE = '8f26835d66a7d2114de88b4bf4656849f0436248fa8826b7ee293366a4f3a055'


def marked_columns(path, variant):
    if variant not in ('paired26', 'stress47') or sha256(path.read_bytes()).hexdigest() != PAIR_TABLE:
        raise ValueError('wrong comparison or paired measurements')
    selected = set()
    with path.open() as stream:
        for row in csv.DictReader(stream):
            paired = all(abs(float(row[key]) - 760) <= 10
                         for key in ('static_depth_mm', 'late_lidar_mm'))
            if paired or variant == 'stress47':
                selected.add((int(row['x']), int(row['y'])))
    if len(selected) != (26 if variant == 'paired26' else 47):
        raise ValueError('unexpected P3 selection')
    return selected


def revise(original, base, variant):
    if sha256((base / 'map.checkpoint').read_bytes()).hexdigest() != CHECKPOINT:
        raise ValueError('R1948 only')
    selected = marked_columns(base / 'paired.csv', variant)
    # The planning view maps inactive 3 to 0 and carries activity separately.
    states = np.frombuffer(original.volume.states, 'u1')
    original_grid = np.where(original.volume.active, states, np.uint8(3)).reshape(159, 197, 149)
    if original_grid.tobytes() != Path('native.bin').read_bytes():
        raise ValueError('native restore mismatch')
    changed = original_grid.copy()
    # Test only the collision hypothesis at 770..980 mm. No interpolation below.
    for x, y in selected:
        stack = changed[77:98, y, x]
        stack[stack == 2] = 1
    z, y, x = np.nonzero(original_grid != changed)
    if set(zip(x, y)) != selected or (variant == 'stress47' and len(z) != 52):
        raise ValueError('unexpected voxel delta')
    with Path(variant + '-delta.csv').open('w') as stream:
        writer = csv.writer(stream)
        writer.writerow(('x', 'y', 'z', 'before', 'after'))
        writer.writerows(zip(x, y, z, original_grid[z, y, x], changed[z, y, x]))
    config = ObserverConfiguration.load(base / 'geometry.yaml', base / 'observer.yaml')
    meta = json.loads((base / 'metadata.json').read_text())
    columns = []
    with Path('columns.csv').open() as stream:
        for row in csv.DictReader(stream):
            i, j = int(row['x']), int(row['y'])
            top = float(row['top_z'])
            occupied = bool(int(row['occupied']))
            if (i, j) in selected:
                indices = np.flatnonzero(changed[:, j, i] == 2)
                occupied = bool(len(indices))
                top = float(.53 + (indices[-1] + 1) * .01) if occupied else 0.
            columns.append(dict(x=i, y=j, active_count=int(row['active']),
                                known_count=int(row['known']), has_occupied=occupied, top_z=top))
    data = changed.tobytes()
    return assemble_snapshot(config, dict(meta['identity'], epoch=2), 1, columns, data,
                             scene_revision=sha256(data).hexdigest()[:32],
                             request_id='offline-only-' + variant)
