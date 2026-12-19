"""Independent voxel audit of the private study scene, including clipped top cells."""
import hashlib
import json
import math

import numpy as np

from luggage_packing.height_envelope import build_height_envelope
from luggage_planning.placement_prior.volume import (
    DEFAULT_CONSERVATIVE_Z_SLIT_M, MAX_PRIVATE_OBSTACLE_BOXES,
    _close_conservative_z_slits, _partitions,
)


def _masks(current, height):
    """Recover the two bounds without using surface heights as free-space evidence."""
    volume = current.volume
    shape = volume.dimensions_xyz[::-1]
    active = np.frombuffer(bytes(volume.active), dtype=bool).reshape(shape)
    states = np.frombuffer(volume.states, dtype=np.uint8)
    if volume.cargo_geometry_json:
        # Exact published cargo has a different native mask. As in volume.py,
        # retain the exact object and never simplify that composite scene.
        from luggage_packing.cargo_constraints import CargoConstraints
        from luggage_packing.placement_volume_query import evidence_from_volume
        states = CargoConstraints(volume.cargo_geometry_json).sensor_states(evidence_from_volume(volume))
    states = states.reshape(shape)
    slit = DEFAULT_CONSERVATIVE_Z_SLIT_M
    closed = _close_conservative_z_slits(
        active & (states != 1), active, math.floor((slit + 1e-9) / volume.resolution_m))
    if volume.cargo_geometry_json:
        return closed, None
    source = current.source
    binding = json.dumps([source.scene_revision, source.geometry_hash, source.map_revision,
                          hashlib.sha256(current.surface.confirmation_json).hexdigest()])
    envelope = build_height_envelope(
        source=binding, states=states, active=active, closed=closed,
        origin_xyz=volume.origin_container, resolution_m=volume.resolution_m,
        ceiling_z=current.surface.record()['ceiling_z_container'], box_height_m=height,
        slit_m=slit, version=1)
    return closed, envelope


def budget_failure(current, height):
    """Only on overflow, finish counting the partition that the builder cut short."""
    native, envelope = _masks(current, height)
    blocked = native if envelope is None else envelope.blocked
    boxes = sum(1 for _ in _partitions(blocked))
    return dict(path='exact_cargo' if envelope is None else 'height_envelope',
                native_boxes=boxes if envelope is None else sum(1 for _ in _partitions(native)),
                boxes=boxes, limit=MAX_PRIVATE_OBSTACLE_BOXES)


def audit_scene(current, report):
    """Prove the *emitted* map equals the intended superset of native closure."""
    native, envelope = _masks(current, report['height_m'])
    expected = native if envelope is None else envelope.blocked
    # Reconstruct the partition, then bind both masks and the box count to
    # the actual producer's report. CDR geometry is audited independently
    # during verification without decoding every ROS object a second time here.
    actual = np.zeros_like(native)
    count = 0
    for x, right, y, back, z, end in _partitions(expected):
        actual[z:end, y:back, x:right] = True
        count += 1
    report['lost_cells'] = int((native & ~actual).sum())
    if (report['lost_cells'] or count != report['boxes'] or not np.array_equal(actual, expected)
            or int((actual & ~native).sum()) != report['added_cells']
            or hashlib.sha256(native).hexdigest() != report['native_sha256']
            or hashlib.sha256(actual).hexdigest() != report['blocked_sha256']):
        raise ValueError('STUDY_MAP_COVERAGE_MISMATCH')
    if envelope is not None:
        if envelope.digest != report['digest']:
            raise ValueError('STUDY_ENVELOPE_MISMATCH')
        z = np.arange(actual.shape[0])[:, None, None]
        unknown = envelope.active & (envelope.states == 0)
        # Columns without a valid interval are fully blocked and unclassified.
        valid = unknown & envelope.has_clearance
        report.update(unknown_below=int((valid & (z < envelope.lower)).sum()),
                      unknown_above=int((valid & (z >= envelope.upper)).sum()),
                      unknown_no_clearance=int((unknown & ~envelope.has_clearance).sum()))
    return envelope
