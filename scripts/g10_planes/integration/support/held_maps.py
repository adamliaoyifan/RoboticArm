"""Read-only, request-local held scenes. Neither clearance nor support authority."""
from dataclasses import dataclass, replace
from hashlib import sha256
import math

import numpy as np
from scipy.spatial.transform import Rotation

from luggage_description.placement_rotation import placement_rotation
from luggage_packing.cargo_constraints import CargoConstraints
from luggage_packing.placement_volume_query import evidence_from_volume
from luggage_planning.joint_operation.frozen_scene import decode_scene
from luggage_planning.joint_operation.search_keys import input_key
from luggage_planning.joint_operation.study_scene import StudySceneIdentity
from luggage_planning.joint_operation.study_scene_map import budget_failure
from luggage_planning.placement_prior.cargo_scene import compose_cargo
from luggage_planning.placement_prior.contracts import Snapshot
from luggage_planning.placement_prior.snapshot import COLUMN_PREFIX
from luggage_planning.placement_prior.volume import (
    DEFAULT_CONSERVATIVE_Z_SLIT_M, MAX_PRIVATE_OBSTACLE_BOXES, _close_conservative_z_slits,
    _partitions, blocked_volume_runs,
)

PREFIX = COLUMN_PREFIX + 'voxel-'


@dataclass(frozen=True)
class HeldMaps:
    carry: Snapshot
    retreat: Snapshot
    report: dict


def _native(volume):
    """Use the sensor component only alongside the exact published cargo."""
    shape = volume.dimensions_xyz[::-1]
    active = np.frombuffer(bytes(volume.active), dtype=bool).reshape(shape)
    if volume.cargo_geometry_json:
        states = CargoConstraints(volume.cargo_geometry_json).sensor_states(evidence_from_volume(volume))
    else:
        states = np.frombuffer(volume.states, dtype=np.uint8)
    blocked = active & (states.reshape(shape) != 1)
    gap = math.floor((DEFAULT_CONSERVATIVE_Z_SLIT_M + 1e-9) / volume.resolution_m)
    return active, blocked, _close_conservative_z_slits(blocked, active, gap)


def _partition(current, height, native, exact_cargo):
    # The native partition includes D2's conservative 4 cm vertical slit closure.
    count = sum(1 for _ in _partitions(native))
    fallback = count > MAX_PRIVATE_OBSTACLE_BOXES and not exact_cargo
    report = {}
    try:
        boxes = blocked_volume_runs(current.volume, current.surface,
            exact_cargo_present=exact_cargo, envelope_height_m=height if fallback else None,
            scene_report=report)
    except ValueError as error:
        if str(error) != 'private obstacle budget exceeded':
            raise
        counts = budget_failure(current, height)
        raise ValueError(f"HELD_MAP_CAPACITY: {counts['path']} {counts['boxes']} > {counts['limit']}") from error
    if (report['native_boxes'] != count or report['native_sha256'] != sha256(native).hexdigest()
            or (report['path'] == 'height_envelope') != fallback):
        raise ValueError('HELD_NATIVE_PARTITION_MISMATCH')
    report['height_m'] = height
    return boxes, report


def _world_rows(boxes, world):
    rows = np.empty((len(boxes), 10))
    if boxes:
        centers, dimensions = np.asarray(boxes).transpose(1, 0, 2)
        rows[:, :3] = Rotation.from_quat(world.quaternion_xyzw).apply(centers) + world.translation
        rows[:, 3:7] = world.quaternion_xyzw
        rows[:, 7:] = dimensions
    return rows


def _raster(rows, volume, ceiling, world):
    """Invert each decoded world pose and require whole grid faces, including clipped roof."""
    cells = np.zeros(volume.dimensions_xyz[::-1], dtype=bool)
    if not len(rows):
        return cells
    if (not np.isfinite(rows).all() or np.any(rows[:, 7:] <= 0.)
            or not np.allclose(rows[:, 3:7], world.quaternion_xyzw, rtol=0., atol=1e-10)):
        raise ValueError('HELD_VOXEL_TRANSFORM')
    centers = Rotation.from_quat(world.quaternion_xyzw).inv().apply(rows[:, :3] - world.translation)
    lower, upper = centers - rows[:, 7:]/2, centers + rows[:, 7:]/2
    origin, pitch = np.asarray(volume.origin_container), volume.resolution_m
    start = np.rint((lower - origin)/pitch).astype(np.int64)
    stop = np.rint((upper - origin)/pitch).astype(np.int64)
    stop[np.abs(upper[:, 2] - ceiling) < 1e-9, 2] = volume.dimensions_xyz[2]
    ends = origin + stop*pitch
    ends[:, 2] = np.minimum(ends[:, 2], ceiling)
    if (np.any(start < 0) or np.any(stop > volume.dimensions_xyz) or np.any(stop <= start)
            or not np.allclose(origin + start*pitch, lower, rtol=0., atol=1e-9)
            or not np.allclose(ends, upper, rtol=0., atol=1e-9)):
        raise ValueError('HELD_VOXEL_FACES')
    for (x, y, z), (right, back, top) in zip(start.tolist(), stop.tolist()):
        cells[z:top, y:back, x:right] = True
    return cells


def audit_phase(cdr, reference, volume, ceiling, masks, report):
    """Decode both the obstacle boxes and the rest of the ROS PlanningScene."""
    import held_map_cdr
    rows = held_map_cdr.split(cdr, PREFIX, reference.scene_cdr)
    actual = _raster(rows, volume, ceiling, reference.world_from_container)
    active, raw, native = masks
    lost = int(np.count_nonzero(native & ~actual))
    added = int(np.count_nonzero(actual & ~native))
    if (lost or np.any(raw & ~actual) or np.any(actual & ~active)
            or len(rows) != report['boxes'] or added != report['added_cells']
            or sha256(actual).hexdigest() != report['blocked_sha256']):
        raise ValueError(f'HELD_MAP_COVERAGE: lost={lost}, added={added}, boxes={len(rows)}')
    return dict(boxes=len(rows), lost=lost, added=added, lost_entities=0,
                cdr_sha256=sha256(cdr).hexdigest(), raster_sha256=sha256(actual).hexdigest())


def build_maps(current, case, settled, *, owner, capture=None):
    """From the frozen S0 unloaded world and actual settled pose to two audited scenes."""
    import held_map_cdr
    base = case.world
    source = current.source
    if ((base.scene_revision, base.geometry_hash, base.map_revision, base.surface_cdr) !=
            (source.scene_revision, source.geometry_hash, source.map_revision, current.surface.surface_cdr)):
        raise ValueError('HELD_MAP_SOURCE_MISMATCH')
    container = base.world_from_container
    rotation = placement_rotation(container.inverse().compose(settled).quaternion_xyzw)
    height = rotation.extents(case.wdh)[2]
    identity = StudySceneIdentity.pin(current, owner, height)
    scene = decode_scene(base.scene_cdr)
    if case.name.startswith(COLUMN_PREFIX) or any(
            obj.id.startswith(COLUMN_PREFIX) for obj in scene.world.collision_objects):
        raise ValueError('UNLOADED_MAP_BASELINE_REQUIRED')
    exact_cargo = compose_cargo(scene, current.volume, container)
    masks = _native(current.volume)
    boxes, report = _partition(current, height, masks[2], exact_cargo)
    rows = _world_rows(boxes, container)
    ceiling = current.surface.record()['ceiling_z_container']
    phases = case.scenes(settled)
    key = input_key('held-map-v1', identity, base.identity, case.name, case.wdh,
                    case.tcp_from_box, case.start_tcp, settled, rotation.depth_up)
    report.update(key=key, axis='D' if rotation.depth_up else 'H', owner=owner,
                  raw_blocked=int(np.count_nonzero(masks[1])), evidence=identity.evidence_sha256,
                  static_entities=[o.id for o in scene.world.collision_objects])
    outputs = {}
    for phase in ('carry', 'retreat'):
        reference = phases.for_phase(phase)
        # An exact carried/retained payload is the only allowed phase delta.
        # Never accept two similarly corrupted phase templates as a reference.
        expected = scene.world.collision_objects
        actual = decode_scene(reference.scene_cdr).world.collision_objects
        if actual[:len(expected)] != expected or len(actual) != len(expected) + int(phase == 'retreat'):
            raise ValueError('HELD_STATIC_ENTITY_MISMATCH')
        cdr = held_map_cdr.append(reference.scene_cdr, PREFIX, rows)
        if capture is not None:
            capture(phase, cdr)
        audit = audit_phase(cdr, reference, current.volume, ceiling, masks, report)
        audit['key'] = input_key('held-map-phase-v1', key, phase, audit['cdr_sha256'])
        report[phase] = audit
        outputs[phase] = replace(reference, scene_cdr=cdr, scene_content_hash=audit['cdr_sha256'])
    return HeldMaps(**outputs, report=report)
