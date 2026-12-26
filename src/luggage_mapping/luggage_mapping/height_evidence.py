"""Read-only, multi-view height proposals on a single O acquisition window.

XY indices use the native grid. Z is absolute in container_link, in metres.
Qualification concerns height only. No contact, load or free-space authority.
"""
from collections import defaultdict
from dataclasses import dataclass
from hashlib import sha256
import math
from statistics import median

from .height_rays import FixtureCalibration, Hit, project
from .placement_surface import _check_geometry
from .snapshot import MapSnapshot, bound_surface_record
from .source import OperationMapSource, source_lifecycle_progress
from .surface import freeze


@dataclass(frozen=True)
class Layer:
    x: int
    y: int
    z_container: float
    low_z_container: float | None
    high_z_container: float | None
    instance_id: str
    qualified: bool
    reasons: tuple[str, ...]
    hits: tuple[Hit, ...]
    latest_stamp_ns: int
    latest_conflict: Hit | None
    raw_high_z_container: float
    acquisitions: int
    views: int


@dataclass(frozen=True)
class Face:
    indices: tuple[int, ...]  # into HeightEvidence.layers
    z_container: float


@dataclass(frozen=True)
class HeightEvidence:
    source: OperationMapSource
    calibration_digest: str
    layers: tuple[Layer, ...]
    faces: tuple[Face, ...]

    def current(self, snapshot, calibration_digest):
        return (self.source == snapshot.source == snapshot.volume.source
                and self.calibration_digest == calibration_digest)


def _window(start, end, frames, receipts):
    """Require all and only the integrated revisions since the last scene change."""
    if (end.producer != 'observer' or not source_lifecycle_progress(start, end)
            or len(receipts) != len(frames) or not frames
            or end.observed_revision != start.observed_revision + len(frames)):
        raise ValueError('INCOMPLETE_OBSERVATION_WINDOW')
    fixed = ('geometry_hash', 'config_digest', 'clock_domain', 'initialization_id',
             'declared_by', 'initialization_stamp_ns', 'verified_empty_sha256')
    last_stamp = start.last_integrated_stamp_ns
    for rev, (f, r) in enumerate(zip(frames, receipts), start.observed_revision + 1):
        last_stamp = max(last_stamp, f['stamp_ns'])
        if (f['stamp_ns'] <= start.last_integrated_stamp_ns
                or r['status'] != 'INTEGRATED' or r['observed_revision'] != rev
                or r['input_stamp_ns'] != f['stamp_ns']
                or r['last_integrated_stamp_ns'] != last_stamp
                or r['raw_points'] != len(f['points_m']) or r['accepted_points'] != r['raw_points']
                or r['frame_sha256'] != sha256(freeze(f)).hexdigest()
                or str(r['epoch']) != end.epoch or f['epoch'] != r['epoch']
                or any(r[k] != getattr(end, k) for k in fixed)
                or any(f[k] != r[k] for k in ('sensor_id', 'observation_id', 'geometry_hash', 'clock_domain'))):
            raise ValueError('OBSERVATION_RECEIPT_MISMATCH')
    if last_stamp != end.last_integrated_stamp_ns or receipts[-1]['map_revision'] != end.map_revision:
        raise ValueError('STALE_HEIGHT_WINDOW')


def _bands(hits, jump):
    """Split by total span so a chain of returns cannot bridge a step."""
    band = []
    for hit in sorted(hits, key=lambda h: h.point_container[2]):
        if band and hit.point_container[2] - band[0].point_container[2] > jump:
            yield tuple(band)
            band = []
        band.append(hit)
    yield tuple(band)


def _layer(volume, x, y, band, column, calibration):
    # Raw and colour-aligned representations of one physical exposure share
    # one sensor/stamp vote. Never discount a common bound for extra frames.
    fixture = (volume.source.declared_by == 'offline-fixture'
               and volume.source.scene_revision == 'held-empty-s0')
    frames = defaultdict(list)
    for h in band:
        if fixture and h.eligible:
            frames[h.sensor_id, h.frame_stamp_ns].append(h)
    views = defaultdict(list)
    for exposure in frames.values():
        if len({h.view_id for h in exposure}) == 1:
            views[exposure[0].view_id].append(median(h.point_container[2] for h in exposure))
    reasons = []
    if not fixture:
        reasons.append('NO_FIELD_CALIBRATION')
    if sum(map(len, views.values())) < 3 or len(views) < 2:
        reasons.append('INSUFFICIENT_INDEPENDENT_VIEWS')
    identities = {h.instance_id for h in band}
    if len(identities) != 1 or any(h.edge for h in band):
        reasons.append('INSTANCE_EDGE')
    errors = calibration.errors.total()
    if errors is None:
        reasons.append('UNCALIBRATED_ERRORS')
    heights = [h.point_container[2] for h in band]
    z = median(median(v) for v in views.values()) - calibration.bias_m if views else median(heights)
    low = high = None
    if errors is not None and views:
        low = min(heights) - calibration.bias_m - errors
        high = max(heights) - calibration.bias_m + errors
    # The independent map must still contain the actual measured top.
    nx, ny, nz = volume.dimensions_xyz
    offset = x + nx*y
    occupied = next((k for k in range(nz-1, -1, -1)
                     if volume.states[offset + nx*ny*k] == 2), None)
    if (occupied is None or volume.evidence_sources[offset + nx*ny*occupied] != 1
            or any(math.floor((h-volume.origin_container[2])/volume.resolution_m) != occupied
                   for h in heights)):
        reasons.append('NATIVE_TOP_DISAGREEMENT')
    conflicts = [h for h in column if not heights[0] <= h.point_container[2] <= heights[-1]]
    if conflicts:
        reasons.append('MULTIPLE_HEIGHTS')
    return Layer(x, y, z, low, high, band[0].instance_id if len(identities) == 1 else '',
                 not reasons, tuple(reasons), band, max(h.stamp_ns for h in band),
                 max(conflicts, key=lambda h: h.stamp_ns, default=None),
                 max(h.point_container[2] for h in column), len(frames), len(views))


def _faces(layers, jump):
    # Connected proposals only. Never fill a hole or infer common ownership.
    pending = {(l.x, l.y): i for i, l in enumerate(layers) if l.qualified}
    while pending:
        _, first = pending.popitem()
        indices = [first]
        lo = hi = layers[first].z_container
        for index in indices:
            cell = layers[index]
            for dx, dy in ((1, 0), (0, 1), (-1, 0), (0, -1)):
                key = (cell.x+dx, cell.y+dy)
                if key not in pending:
                    continue
                other = layers[pending[key]]
                a, b = min(lo, other.z_container), max(hi, other.z_container)
                if other.instance_id == cell.instance_id and b-a <= jump:
                    indices.append(pending.pop(key))
                    lo, hi = a, b
        yield Face(tuple(indices), median(layers[i].z_container for i in indices))


def build_height_evidence(snapshot: MapSnapshot, *, start: OperationMapSource,
                          frames, receipts, calibration: FixtureCalibration) -> HeightEvidence:
    """Use a complete window after a stable-scene boundary, never carry votes over a change."""
    volume = snapshot.volume
    if snapshot.source != volume.source:
        raise ValueError('MAP_SOURCE_MISMATCH')
    record = bound_surface_record(snapshot.surface, volume)
    _check_geometry(volume, snapshot.source, record)
    _window(start, snapshot.source, frames, receipts)
    if not math.isfinite(calibration.bias_m) or not 0 < calibration.max_jump_m <= volume.resolution_m:
        raise ValueError('INVALID_HEIGHT_CALIBRATION')
    columns = defaultdict(list)
    nx, ny, nz = volume.dimensions_xyz
    for frame in frames:
        for hit in project(frame, calibration):
            x, y, k = (math.floor((p-o)/volume.resolution_m)
                       for p, o in zip(hit.point_container, volume.origin_container))
            if (0 <= x < nx and 0 <= y < ny and 0 <= k < nz
                    and volume.active[x + nx*(y + ny*k)]):
                columns[x, y].append(hit)
    layers = tuple(_layer(volume, x, y, band, hits, calibration)
                   for (x, y), hits in sorted(columns.items())
                   for band in _bands(hits, calibration.max_jump_m))
    return HeightEvidence(snapshot.source, calibration.digest, layers,
                          tuple(_faces(layers, calibration.max_jump_m)))
