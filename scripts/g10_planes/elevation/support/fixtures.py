"""Controlled S2 observation and load adapters. Never use with a field map."""

from dataclasses import asdict, dataclass
from hashlib import sha256
import json
import math

from luggage_packing.held_support import Cell, Load, Scenario, SupportBody, SupportSnapshot


CARRYON = (.55, .4, .25)


def controlled_load(size_wdh=CARRYON):
    volume = math.prod(size_wdh)
    mass = min(23., max(2., volume*(119.7 + 468.5*volume)))
    weight = 9.81*mass
    return Load((weight, weight), (0., 0., 0., 0.), max_span_m=.85,
                max_seam_m=.18, max_bending_nm=45., max_transfer_n=25.,
                max_differential_m=.0005, lateral_ratio=.1)


def controlled_body(instance_id, base_xy_container):
    return SupportBody(instance_id, base_xy_container, stiffness_pa_per_m=2.e6,
                       compression_m=.001, closure_m=.001, min_reaction_n=1.,
                       remaining_n=250., max_pressure_pa=5000., static_friction=.4,
                       max_settlement_m=.003, chain_verified=True,
                       material_in_domain=True, qualified_weight_n=(10., 230.))


@dataclass(frozen=True)
class Frame:
    pose_id: str
    stamp_ns: int
    cells: tuple[Cell, ...]


def observe(center_xy_container, footprint, bottom_z_container, *, layout):
    """Generate two independent bounded returns per location on a 10 by 10 plate."""
    def edges(c, size):
        return [c + size*((i-5)/10) for i in range(11)]

    xx, yy = map(edges, center_xy_container, footprint)
    frames = []
    for pose, stamp, bias in (('east', 1, -.0001), ('west', 2, .0001)):
        cells = []
        for ix in range(10):
            for iy in range(10):
                rect = (xx[ix], yy[iy], xx[ix+1], yy[iy+1])
                side = layout(ix, iy)
                if side is None:
                    cells.append(Cell(rect, 'hole'))
                else:
                    z = bottom_z_container + bias
                    cells.append(Cell(rect, 'surface', z-.0002, z+.0002, side))
        frames.append(Frame(pose, stamp, tuple(cells)))
    return tuple(frames)


def snapshot_from_frames(frames, supports):
    """Intersect bounding observations. Duplicating a view cannot qualify a cell."""
    rows = {}
    for frame in frames:
        for cell in frame.cells:
            rows.setdefault(cell.bounds_xy_container, []).append((frame.pose_id, frame.stamp_ns, cell))
    cells = []
    for rect, samples in rows.items():
        poses, stamps, observations = zip(*samples)
        first = observations[0]
        if len(set(poses)) < 2 or len(set(stamps)) < 2:
            cells.append(Cell(rect, 'unknown'))
        elif len({(c.kind, c.instance_id) for c in observations}) > 1:
            cells.append(Cell(rect, 'conflict'))
        elif first.kind == 'surface':
            low = max(c.low_z_container for c in observations)
            high = min(c.high_z_container for c in observations)
            cells.append(Cell(rect, 'surface', low, high, first.instance_id)
                         if low <= high else Cell(rect, 'conflict'))
        else:
            cells.append(first)
    digest = sha256(json.dumps([asdict(f) for f in frames], sort_keys=True).encode()).hexdigest()
    return SupportSnapshot(digest, tuple(cells), tuple(supports), controlled=True)


def controlled_request(center_xy_container, footprint, bottom_z_container, *,
                       split=False, size_wdh=CARRYON):
    """Full pad or two independent 30% strips, centred at the requested pose."""
    x, y = center_xy_container
    w, d = footprint[0]/2, footprint[1]/2
    if split:
        def layout(i, j):
            if i in (1, 2, 3):
                return 'left'
            if i in (6, 7, 8):
                return 'right'
            return None
        bodies = (controlled_body('left', (x-w, y-d, x-.2*w, y+d)),
                  controlled_body('right', (x+.2*w, y-d, x+w, y+d)))
    else:
        def layout(i, j):
            return 'single'
        bodies = (controlled_body('single', (x-w, y-d, x+w, y+d)),)
    frames = observe(center_xy_container, footprint, bottom_z_container, layout=layout)
    return dict(center_xy_container=center_xy_container, footprint=footprint,
                bottom_z_container=bottom_z_container,
                snapshot=snapshot_from_frames(frames, bodies),
                load=controlled_load(size_wdh), scenarios=(Scenario(),))
