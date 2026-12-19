"""Admit exact owner volume and preserve every unknown/occupied active voxel."""
import hashlib
import json
import math
import numpy as np
from luggage_description.cargo_grid_contract import MAX_VOLUME_CELLS

MAX_PRIVATE_OBSTACLE_BOXES = 20_000
# Physically conservative vertical slit closing threshold (metres).
# Any active FREE vertical slit <= 4 cm strictly sandwiched between two blocked
# (UNKNOWN or OCCUPIED) voxels in the same (x, y) column is smaller than every
# robot link, gripper, and luggage thickness and cannot be traversed; closing
# it suppresses pure-LiDAR inter-ring fragmentation without ever turning an
# UNKNOWN or OCCUPIED voxel into FREE, while leaving >= 10 cm free layers open.
DEFAULT_CONSERVATIVE_Z_SLIT_M = 0.04


def _close_conservative_z_slits(blocked, active, max_slit_cells):
    """Conservatively mark active <= max_slit_cells FREE Z-slits as blocked.

    Only closes active cells strictly sandwiched between two blocked cells in
    the same (x, y) column when the entire gap is active and has height
    <= max_slit_cells. Never clears a blocked cell and never marks an inactive
    hull cell as blocked.
    """
    if max_slit_cells <= 0 or blocked.shape[0] < 3:
        return blocked
    nz, ny, nx = blocked.shape
    sentinel = max_slit_cells + 2
    dist_below = np.full((nz, ny, nx), sentinel, dtype=np.int32)
    cur = np.full((ny, nx), sentinel, dtype=np.int32)
    for z in range(nz):
        b = blocked[z]
        a = active[z]
        cur = np.where(b, 0, np.where(a, np.minimum(cur + 1, sentinel), sentinel))
        dist_below[z] = cur

    dist_above = np.full((nz, ny, nx), sentinel, dtype=np.int32)
    cur = np.full((ny, nx), sentinel, dtype=np.int32)
    for z in range(nz - 1, -1, -1):
        b = blocked[z]
        a = active[z]
        cur = np.where(b, 0, np.where(a, np.minimum(cur + 1, sentinel), sentinel))
        dist_above[z] = cur

    gap_len = dist_below + dist_above - 1
    close_mask = (~blocked) & active & (dist_below <= max_slit_cells) & (dist_above <= max_slit_cells) & (gap_len <= max_slit_cells)
    if not np.any(close_mask):
        return blocked
    return blocked | close_mask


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


def blocked_volume_runs(response, confirmed_surface, *, exact_cargo_present=False,
                        max_conservative_z_slit_m=DEFAULT_CONSERVATIVE_Z_SLIT_M,
                        envelope_height_m=None, scene_report=None):
    """Return a conservative container-frame box partition of blocked active cells.

    Adjacent columns merge only with identical vertical run endpoints. Active
    FREE vertical slits strictly sandwiched between blocked cells with height
    <= max_conservative_z_slit_m are conservatively closed into the surrounding
    blocked run so sparse pure-LiDAR scan rings do not shatter the obstacle
    scene; blocked cells are never cleared and inactive hull cells are never
    bridged. Existing scene inflation applies once after merging.
    Inactive hull cells are not certified free; static geometry stays mandatory.
    """
    if (not isinstance(max_conservative_z_slit_m, (int, float)) or
            isinstance(max_conservative_z_slit_m, bool) or
            not math.isfinite(max_conservative_z_slit_m) or
            max_conservative_z_slit_m < 0.0):
        raise ValueError('invalid max_conservative_z_slit_m')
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
    active_arr = np.asarray(active, dtype=bool).reshape((nz, ny, nx))
    states_arr = np.asarray(states, dtype=np.uint8).reshape((nz, ny, nx))
    blocked = active_arr & (states_arr != 1)
    max_slit_cells = int(math.floor((max_conservative_z_slit_m + 1e-9) / resolution))
    if max_slit_cells > 0:
        blocked = _close_conservative_z_slits(blocked, active_arr, max_slit_cells)

    if envelope_height_m is not None:
        if (isinstance(envelope_height_m, bool) or not isinstance(envelope_height_m, (int, float))
                or not math.isfinite(envelope_height_m) or envelope_height_m <= 0
                or max_conservative_z_slit_m != DEFAULT_CONSERVATIVE_Z_SLIT_M):
            raise ValueError('envelope requires positive measured height and default closure')
    use_envelope = envelope_height_m is not None and not exact_cargo_present
    if scene_report is not None:
        scene_report.update(path='exact_cargo' if exact_cargo_present else 'native',
                            height_m=envelope_height_m, added_cells=0,
                            native_sha256=hashlib.sha256(blocked).hexdigest())
    if use_envelope:
        from luggage_packing.height_envelope import build_height_envelope
        source = json.dumps([surface['scene_revision'], surface['geometry_hash'],
                             surface['map_revision'], hashlib.sha256(
                                 confirmed_surface.confirmation_json).hexdigest()])
        envelope = build_height_envelope(
            source=source, states=states_arr, active=active_arr, closed=blocked,
            origin_xyz=origin, resolution_m=resolution, ceiling_z=surface['ceiling_z_container'],
            box_height_m=envelope_height_m, slit_m=max_conservative_z_slit_m)
        if (envelope.source != source or not np.array_equal(envelope.active, active_arr)
                or np.any(blocked & ~envelope.blocked) or np.any(envelope.blocked & ~active_arr)):
            raise ValueError('invalid conservative envelope')
        if scene_report is not None:
            scene_report.update(path='height_envelope', digest=envelope.digest,
                                native_boxes=sum(1 for _ in _partitions(blocked)),
                                added_cells=int(envelope.added.sum()))
        blocked = envelope.blocked

    boxes = []
    for index, (x0, x1, y0, y1, start, stop) in enumerate(_partitions(blocked)):
        if index >= MAX_PRIVATE_OBSTACLE_BOXES:
            raise ValueError('private obstacle budget exceeded')
        bottom = origin[2]+start*resolution
        top = min(origin[2]+stop*resolution, surface['ceiling_z_container'])
        boxes.append(((origin[0]+(x0+x1)*.5*resolution,
                       origin[1]+(y0+y1)*.5*resolution, (bottom+top)/2),
                      ((x1-x0)*resolution, (y1-y0)*resolution, top-bottom)))
    if scene_report is not None:
        if not use_envelope:
            scene_report['native_boxes'] = len(boxes)
        scene_report.update(boxes=len(boxes), remaining=MAX_PRIVATE_OBSTACLE_BOXES-len(boxes),
                            blocked_sha256=hashlib.sha256(blocked).hexdigest())
    return tuple(boxes)


def _partitions(blocked):
    nz, ny, nx = blocked.shape
    padded = np.zeros((nz + 2, ny, nx), dtype=np.int8)
    padded[1:-1] = blocked
    diff_yxz = np.transpose(np.diff(padded, axis=0), (1, 2, 0))
    sy, sx, sz = np.nonzero(diff_yxz == 1)
    _, _, ez = np.nonzero(diff_yxz == -1)
    by_height = {}
    for y, x, start, stop in zip(sy.tolist(), sx.tolist(), sz.tolist(), ez.tolist()):
        by_height.setdefault((start, stop), {}).setdefault(y, []).append(x)

    for (start, stop), rows in sorted(by_height.items()):
        for rectangle in _rectangles(rows):
            yield (*rectangle, start, stop)
