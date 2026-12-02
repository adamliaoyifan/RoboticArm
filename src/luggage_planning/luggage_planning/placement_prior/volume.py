"""Admit exact owner volume and preserve every unknown/occupied active voxel."""
import json
import math
from luggage_description.cargo_grid_contract import MAX_VOLUME_CELLS


def _rectangles(rows):
    """Partition XY cells exactly; extend identical X spans over adjacent rows.

    Integer cell boundaries avoid tolerance-based merging across free holes.
    This is a deterministic partition, not a minimum-box optimization problem.
    """
    rectangles, opened = [], {}
    previous_y = None
    for y in sorted(rows):
        if previous_y is not None and y != previous_y+1:
            rectangles.extend((x0, x1, first, previous_y+1)
                              for (x0, x1), first in opened.items())
            opened = {}
        spans = []
        for x in rows[y]:
            if spans and x == spans[-1][1]:
                spans[-1] = (spans[-1][0], x+1)
            else:
                spans.append((x, x+1))
        current = set(spans)
        for span in list(opened):
            if span not in current:
                rectangles.append((*span, opened.pop(span), y))
        for span in spans:
            opened.setdefault(span, y)
        previous_y = y
    rectangles.extend((x0, x1, first, previous_y+1)
                      for (x0, x1), first in opened.items())
    return sorted(rectangles, key=lambda r: (r[2], r[0], r[3], r[1]))


def blocked_volume_runs(response, confirmed_surface, *, exact_cargo_present=False):
    """Return an exact container-frame box partition of blocked active cells.

    Adjacent columns merge only with identical vertical run endpoints. Free
    and inactive gaps are never bridged. Existing scene inflation applies once
    after merging: dilation distributes over this unchanged obstacle union.
    Inactive hull cells are not certified free; static geometry stays mandatory.
    """
    surface = confirmed_surface.record()
    confirmation = json.loads(confirmed_surface.confirmation_json)
    from luggage_mapping.snapshot import MapVolume, require_surface_volume_binding
    if type(response) is MapVolume:
        require_surface_volume_binding(confirmed_surface,response)
    elif (not response.success or response.frame_id != 'container_link' or
            response.scene_revision != surface['scene_revision'] or
            response.geometry_hash != surface['geometry_hash'] or
            response.map_revision != surface['map_revision'] or
            response.acquisition_stamp_ns != confirmation['acquisition_stamp_ns'] or
            response.map_source != 'measured' or not response.occupancy_confirmed or
            response.has_pending_changes):
        raise ValueError('volume/surface identity or confirmation mismatch')
    nx, ny, nz = response.dimensions_xyz
    if min(nx,ny,nz) <= 0 or nx*ny*nz > MAX_VOLUME_CELLS:
        raise ValueError('volume dimensions exceed bounded contract')
    states, active = tuple(response.states), tuple(response.active)
    if (len(states) != nx*ny*nz or len(active) != len(states) or
            any(v not in (0,1,2) for v in states) or
            any(type(v) is not bool for v in active)):
        raise ValueError('invalid volume cell arrays')
    resolution = response.resolution_m
    origin = tuple(response.origin_container)
    expected_origin = (*surface['origin_xy_container'],surface['floor_z_container'])
    if (not math.isfinite(resolution) or resolution <= 0 or
            abs(resolution-surface['resolution_m']) > 1e-9 or
            len(origin) != 3 or any(not math.isfinite(v) for v in origin) or
            any(abs(a-b)>1e-9 for a,b in zip(origin,expected_origin)) or
            nx != len(surface['state']) or ny != len(surface['state'][0]) or
            nz != math.ceil((surface['ceiling_z_container']-origin[2])/resolution)):
        raise ValueError('volume/surface grid geometry mismatch')
    if exact_cargo_present:
        from luggage_packing.cargo_constraints import CargoConstraints
        from luggage_packing.placement_volume_query import evidence_from_volume
        states = CargoConstraints(response.cargo_geometry_json).sensor_states(evidence_from_volume(response))
    by_height = {}
    run_count = 0
    for y in range(ny):
        for x in range(nx):
            start = None
            for z in range(nz+1):
                index = x + nx*(y+ny*z)
                blocked = z < nz and active[index] and states[index] != 1
                if blocked and start is None:
                    start = z
                if not blocked and start is not None:
                    by_height.setdefault((start, z), {}).setdefault(y, []).append(x)
                    run_count += 1
                    if run_count > 20_000:
                        raise ValueError('private obstacle budget exceeded')
                    start = None
    boxes = []
    for (start, stop), rows in sorted(by_height.items()):
        bottom = origin[2]+start*resolution
        top = min(origin[2]+stop*resolution,surface['ceiling_z_container'])
        for x0, x1, y0, y1 in _rectangles(rows):
            boxes.append(((origin[0]+(x0+x1)*.5*resolution,
                           origin[1]+(y0+y1)*.5*resolution,(bottom+top)/2),
                          ((x1-x0)*resolution,(y1-y0)*resolution,top-bottom)))
    return tuple(boxes)
