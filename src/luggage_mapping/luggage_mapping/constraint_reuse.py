"""Compare complete maps against an already checked motion scene.

This supplies no motion permission. Callers must still admit source lifecycle,
static world, observation, attachment and the native trajectory certificate.
Unknown and occupied cells are both blocked. With an unchanged native grid,
surface and padding, removing blocked cells cannot add collision geometry.
"""
from dataclasses import dataclass
import math

import numpy as np

from luggage_description.frame_contracts import validate_surface
from luggage_mapping.regions import NativeGrid
from luggage_mapping.snapshot import require_surface_volume_binding


SURFACE_CONSTRAINT_FIELDS = (
    'floor_z_container', 'ceiling_z_container', 'resolution_m',
    'origin_xy_container', 'state', 'surface_z_container',
)


@dataclass(frozen=True)
class ConstraintComparison:
    compatible: bool
    relation: str
    changed_cells: int = 0
    added_blocked: int = 0
    removed_blocked: int = 0
    changed_surface_fields: tuple = ()


def _validated_arrays(snapshot):
    volume, source = snapshot.volume, snapshot.source
    if volume.source != source:
        raise ValueError('CONSTRAINT_SNAPSHOT_SOURCE_MISMATCH')
    require_surface_volume_binding(snapshot.surface, volume)
    grid = NativeGrid(volume.resolution_m, volume.origin_container, volume.dimensions_xyz)
    count = math.prod(grid.dimensions_xyz)
    if (type(volume.states) is not bytes or len(volume.states) != count
            or type(volume.active) is not tuple or len(volume.active) != count):
        raise ValueError('CONSTRAINT_COMPLETE_VOLUME_REQUIRED')
    active = np.asarray(volume.active)
    states = np.frombuffer(volume.states, dtype=np.uint8)
    if active.dtype != np.bool_ or np.any(states > 2):
        raise ValueError('CONSTRAINT_INVALID_VOLUME_CELLS')
    surface = snapshot.surface.record()
    validate_surface(surface, source.scene_revision, source.geometry_hash, source.map_revision)
    nx, ny, nz = grid.dimensions_xyz
    if (grid.resolution_m != surface['resolution_m']
            or grid.origin_container != (*surface['origin_xy_container'], surface['floor_z_container'])
            or nx != len(surface['state']) or ny != len(surface['state'][0])
            or nz != math.ceil((surface['ceiling_z_container']-grid.origin_container[2])/grid.resolution_m)):
        raise ValueError('CONSTRAINT_SURFACE_VOLUME_GRID_MISMATCH')
    return grid, surface, states, active


def compare_motion_constraints(checked, current, *, allow_free_discovery=False):
    """Prove current obstacles are contained in checked obstacles, or refuse.

    Occupied support heights remain exact. Optional unknown-to-free floor
    discovery may remove obstacles; it cannot add support or motion permission. The source readers and caller own provenance admission;
    this function neither updates snapshots nor renews any evidence timestamp.
    Malformed evidence raises ValueError instead of entering the reuse path.
    """
    old_grid, old_surface, old, old_active = _validated_arrays(checked)
    new_grid, new_surface, new, new_active = _validated_arrays(current)
    if old_grid != new_grid:
        return ConstraintComparison(False, 'grid_changed')
    if not np.array_equal(old_active, new_active):
        return ConstraintComparison(False, 'active_mask_changed')
    changed = int(np.count_nonzero(old != new))
    added = int(np.count_nonzero(old_active & (old == 1) & (new != 1)))
    removed = int(np.count_nonzero(old_active & (old != 1) & (new == 1)))
    fields = tuple(key for key in SURFACE_CONSTRAINT_FIELDS if old_surface[key] != new_surface[key])
    if fields:
        discovery_only = allow_free_discovery and set(fields) <= {'state', 'surface_z_container'}
        if discovery_only:
            for x, row in enumerate(old_surface['state']):
                for y, state in enumerate(row):
                    before = state, old_surface['surface_z_container'][x][y]
                    after = new_surface['state'][x][y], new_surface['surface_z_container'][x][y]
                    if before != after and not (before == ('unknown', None)
                            and after == ('free', new_surface['floor_z_container'])):
                        discovery_only = False
        if not discovery_only:
            return ConstraintComparison(False, 'surface_changed', changed, added, removed, fields)
    if added:
        return ConstraintComparison(False, 'new_blocked_cells', changed, added, removed)
    relation = 'weaker' if removed else 'equal'
    return ConstraintComparison(True, relation, changed, added, removed)
