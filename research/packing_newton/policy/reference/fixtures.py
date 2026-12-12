"""T controls and translated observations for Humble production admission."""
import hashlib
import itertools
import json
import math
from dataclasses import dataclass

import numpy as np

from luggage_description.container_geometry import cuboid_from_inner_size
from luggage_mapping.observer import ObserverConfiguration, assemble_snapshot
from luggage_mapping.snapshot import require_surface_volume_binding
from luggage_planning.placement_prior.contracts import Transform

from ...cases.fixtures import cells, DIMENSIONS, RESOLUTION, SIZE


@dataclass(frozen=True)
class Slot:
    candidate_id: str
    container_from_box: Transform


def schedule(spec, tuning):
    low, high = spec['xy_cell_range_inclusive']
    offsets = (spec['tune_xy_cells'] if tuning else
               itertools.product(range(low, high + 1), repeat=2))
    return [(name, dx, dy) for dx, dy in offsets for name in spec['fixtures']]


def grid_for(name):
    if name in ('minus', 'equal', 'plus', 'offcentre'):
        # Slot 0 covers exactly 6 x 5 cells. Spread 17, 18 or 19 contacts
        # over three or four rows. The off-centre control is one sided.
        grid = cells('free')
        count = dict(minus=17, equal=18, plus=19, offcentre=10)[name]
        for i in range(count):
            y, x = (i % 5, i // 5) if name == 'offcentre' else divmod(i, 6)
            grid[:10, 18 + y, 17 + x] = 2
        return grid
    return cells('flat' if name == 'structure' else name)


def translate(grid, dx, dy):
    """Clip without wrapping. Unobserved borders stay UNKNOWN."""
    _, ny, nx = grid.shape
    result = np.zeros_like(grid)
    x0, x1 = max(0, dx), min(nx, nx + dx)
    y0, y1 = max(0, dy), min(ny, ny + dy)
    result[:, y0:y1, x0:x1] = grid[:, y0-dy:y1-dy, x0-dx:x1-dx]
    return result


def capture(spec, name, dx, dy):
    grid = translate(grid_for(name), dx, dy)
    descriptor = cuboid_from_inner_size(SIZE, floor_z=spec['floor_z_container']).descriptor()
    encoded = json.dumps(descriptor, sort_keys=True).encode()
    sources = (grid != 0).astype(np.uint8)
    structure_sha = ''
    if name == 'structure':
        sources[grid == 2] = spec['structure_source']
        structure_sha = hashlib.sha256((sources == 3).tobytes()).hexdigest()
    config = ObserverConfiguration(encoded, RESOLUTION, hashlib.sha256(
        encoded + str(RESOLUTION).encode() + structure_sha.encode()).hexdigest(),
        grid.shape[::-1], structure_sha)
    identity = dict(epoch=1, map_revision=7, observed_revision=9,
                    last_integrated_stamp_ns=12_000_000_000, clock_domain='ros',
                    geometry_hash=descriptor['geometry_hash'], config_digest=config.config_digest)
    nz, ny, nx = grid.shape
    known = (grid != 0).sum(axis=0)
    cargo = (grid == 2) & (sources == 1)
    tops = np.where(cargo.any(axis=0), nz - cargo[::-1].argmax(axis=0), 0)
    columns = [dict(x=x, y=y, active_count=nz, known_count=int(known[y, x]),
                    has_occupied=bool(tops[y, x]),
                    top_z=descriptor['floor_z'] + int(tops[y, x])*RESOLUTION)
               for y in range(ny) for x in range(nx)]
    snapshot = assemble_snapshot(config, identity, 2, columns, grid.tobytes(),
                                 evidence_sources=sources.tobytes(),
                                 scene_revision='synthetic-T', request_id='N2')
    require_surface_volume_binding(snapshot.surface, snapshot.volume)
    return snapshot


def candidates(spec, dx, dy):
    slots = []
    for i, (x, y, bottom, turn) in enumerate(spec['candidate_x_y_bottom_cells_quarter_turns']):
        centre = ((x+dx)*RESOLUTION, (y+dy)*RESOLUTION,
                  spec['floor_z_container'] + bottom*RESOLUTION + DIMENSIONS[2]/2)
        half_yaw = turn * math.pi/4
        slots.append(Slot(f'c{i}', Transform(centre, (0., 0., math.sin(half_yaw), math.cos(half_yaw)))))
    return tuple(slots)
