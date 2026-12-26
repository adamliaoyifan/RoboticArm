"""S2 controlled interventions on a frozen carryon footprint."""

from dataclasses import replace

from g10_planes.elevation.support.fixtures import (
    controlled_body, controlled_load, observe, snapshot_from_frames)
from g10_planes.integration.support.workload import sizes
from luggage_packing.held_support import Scenario


def _layout(case):
    def single(i, j):
        if case in ('area59', 'area60') and not 2 <= i < 8:
            return None
        if case == 'area59' and (i, j) == (2, 0):
            return None
        if case == 'hole' and (i, j) == (5, 5):
            return None
        return 'single'

    def pair(i, j):
        if i in (1, 2, 3):
            return 'left'
        if i in (6, 7, 8):
            return 'right'
        return None

    return pair if case.startswith('pair_') else single


def _shift_height(frame, selected, delta):
    cells = tuple(replace(c, low_z_container=c.low_z_container+delta,
                          high_z_container=c.high_z_container+delta)
                  if selected(i, c) else c for i, c in enumerate(frame.cells))
    return replace(frame, cells=cells)


def prepare(case):
    size = sizes()['carryon']
    center, height = (0., 0.), .30
    frames = observe(center, size[:2], height, layout=_layout(case))
    load = controlled_load(size)
    if case.startswith('pair_'):
        bodies = (controlled_body('left', (-.25, -.20, -.05, .20)),
                  controlled_body('right', (.05, -.20, .25, .20)))
    else:
        bodies = (controlled_body('single', (-.30, -.20, .30, .20)),)

    # Each intervention changes one factor of the corresponding good request.
    if case == 'repeat_only':
        frames = (frames[0], frames[0])
    if case == 'bump':
        frames = tuple(_shift_height(f, lambda i, c: i == 55, .012) for f in frames)
    if case == 'conflict':
        frames = frames[0], _shift_height(frames[1], lambda i, c: i == 55, .012)
    if case == 'pair_height':
        frames = tuple(_shift_height(f, lambda i, c: c.instance_id == 'right', -.012)
                       for f in frames)
    if case == 'pair_capacity':
        bodies = bodies[0], replace(bodies[1], remaining_n=20.)
    if case == 'pair_pressure':
        bodies = replace(bodies[0], max_pressure_pa=350.), bodies[1]
    if case == 'pair_tipping':
        bodies = bodies[0], replace(bodies[1], base_xy_container=(.18, -.20, .25, .20))
    if case == 'pair_span':
        load = replace(load, max_span_m=.10)
    if case == 'pair_com':
        load = replace(load, com_offsets_m=(0., 0., .4*size[0], 0.))
    return frames, dict(center_xy_container=center, footprint=size[:2],
                        bottom_z_container=height, snapshot=snapshot_from_frames(frames, bodies),
                        load=load, scenarios=(Scenario(),))
