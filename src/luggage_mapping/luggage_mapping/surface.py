"""Read-only join of OCC's typed grid and acquisition/confirmation publication.

The existing v2 grid does not carry occupancy_confirmed or map_source. Reading
it alone cannot prove that the preceding placement was observed. Join matching
revisions and verify grid contents, and retain only measured, confirmed maps.
No callbacks or operations here mutate the map owner.
"""
from dataclasses import asdict, dataclass
import hashlib
import json
import math
from threading import Lock

import numpy as np


def freeze(value):
    return json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()


ELEVATION_FIELDS = ('valid', 'mean_z_container', 'var_z_m2', 'scan_count', 'last_stamp_ns')
_MAX_VARIANCE = float(np.finfo(np.float32).max)
_ELEVATION_DTYPE = np.dtype([('mean_z_container', '<f8'), ('last_stamp_ns', '<i8'),
                             ('var_z_m2', '<f4'), ('scan_count', '<u4')])


def elevation_columns(layer, count, floor_z_container, ceiling_z_container):
    """Validate V1 wire domains before packing the canonical SHA-256 input."""
    if (layer.get('frame_id') != 'container_link'
            or any(not isinstance(layer.get(k), list) or len(layer[k]) != count
                   for k in ELEVATION_FIELDS)):
        raise ValueError('ELEVATION_GRID_MISMATCH')
    for valid, mean, variance, scans, stamp in zip(*(layer[k] for k in ELEVATION_FIELDS)):
        if (type(valid) is not bool or type(scans) is not int or not 0 <= scans < 2**32
                or type(stamp) is not int or not 0 <= stamp < 2**63
                or valid != (scans > 0) or valid != (stamp > 0)
                or type(mean) not in (int, float) or not floor_z_container <= mean <= ceiling_z_container
                or type(variance) not in (int, float) or not 0 <= variance <= _MAX_VARIANCE
                or (not valid and (mean != floor_z_container or variance != 0))):
            raise ValueError('ELEVATION_GRID_MISMATCH')
    data = np.empty(count, dtype=_ELEVATION_DTYPE)
    for name in data.dtype.names:
        data[name] = layer[name]
    if not np.array_equal(data['var_z_m2'], layer['var_z_m2']):
        raise ValueError('ELEVATION_GRID_MISMATCH')
    return data


@dataclass(frozen=True)
class DiscrepancyReceipt:
    checked_count: int
    invalid_count: int
    reason_counts: dict
    digest: str

    @classmethod
    def build(cls, layer, mask, reasons):
        digest = hashlib.sha256(freeze(dict(evidence_digest=layer['evidence_digest'],
                                           support_valid=mask, reason_counts=reasons))).hexdigest()
        return cls(sum(layer['valid']), sum(reasons.values()), reasons, digest)


def require_elevation_binding(record, metadata, volume=None, *, assembling=False):
    """Match the raw immutable layer to the observer lease and native grid."""
    layer = metadata.get('elevation_stats_v1')
    source = metadata.get('observer_source')
    if not isinstance(layer, dict) or not isinstance(source, dict):
        raise ValueError('CROSS_LAYER_REVISION_MISMATCH')
    # The native epoch is uint64. The operation source and v2 surface use a string.
    expected = {key: source.get(key) for key in (
        'map_revision', 'observed_revision', 'last_integrated_stamp_ns', 'geometry_hash',
        'config_digest', 'clock_domain', 'initialization_id', 'declared_by',
        'initialization_stamp_ns', 'verified_empty_sha256')}
    expected['epoch'] = metadata.get('epoch')
    digest = layer.get('evidence_digest')
    if (metadata.get('source') != 'observer' or source.get('producer') != 'observer'
            or type(expected['epoch']) is not int or str(expected['epoch']) != source.get('epoch')
            or freeze(layer.get('identity')) != freeze(expected)
            or type(layer.get('validity_generation')) is not int
            or layer['validity_generation'] <= 0
            or layer['validity_generation'] != source.get('validity_generation')
            or metadata.get('validity_generation') != source.get('validity_generation')
            or any(metadata.get(k) != v for k, v in expected.items())
            or any(record[k] != expected[k] for k in ('config_digest', 'observed_revision',
                   'last_integrated_stamp_ns') if k in record)
            or any(record.get(k) != source.get(k) for k in (
                'epoch', 'map_revision', 'geometry_hash', 'validity_generation', 'scene_revision'))
            or record.get('content_digest') != source.get('content_sha256')
            or record.get('stamp_ns') != (source.get('last_integrated_stamp_ns')
                                          or source.get('initialization_stamp_ns'))
            or metadata.get('acquisition_stamp_ns') != source.get('last_integrated_stamp_ns')
            or metadata.get('elevation_evidence_digest') != digest
            or (volume is not None and (source != asdict(volume.source)
                                        or volume.elevation_evidence_digest != digest))):
        raise ValueError('CROSS_LAYER_REVISION_MISMATCH')

    try:
        _check_elevation_grid(record, metadata, layer, volume)
    except (KeyError, TypeError, ArithmeticError) as exc:
        raise ValueError('ELEVATION_GRID_MISMATCH') from exc
    if not assembling:
        mask, receipt = layer.get('support_valid'), metadata.get('discrepancy_receipt')
        reasons = receipt.get('reason_counts') if isinstance(receipt, dict) else None
        if (not isinstance(mask, list) or len(mask) != len(layer['valid'])
                or any(type(v) is not bool or (v and not raw) for v, raw in zip(mask, layer['valid']))
                or not isinstance(reasons, dict)
                or any(type(v) is not int or v <= 0 for v in reasons.values())
                or sum(reasons.values()) != sum(layer['valid'])-sum(mask)
                or receipt != asdict(DiscrepancyReceipt.build(layer, mask, reasons))):
            raise ValueError('CROSS_LAYER_REVISION_MISMATCH')


def _check_elevation_grid(record, metadata, layer, volume):
    geometry = metadata['geometry_descriptor']
    floor, ceiling = geometry['floor_z'], geometry['ceiling_z']
    resolution = record['resolution_m']
    if type(resolution) not in (float, int) or not math.isfinite(resolution) or resolution <= 0:
        raise ValueError('ELEVATION_GRID_MISMATCH')
    origin = [-geometry['length']/2, -geometry['width']/2, floor]
    dims = [math.ceil(extent/resolution) for extent in
            (geometry['length'], geometry['width'], ceiling-floor)]
    nx, ny, nz = dims
    if (record.get('frame_id') != 'container_link' or record.get('height_datum') != 'container_origin'
            or geometry['geometry_hash'] != metadata['geometry_hash']
            or [metadata.get('nx'), metadata.get('ny')] != [nx, ny]
            or metadata.get('resolution') != resolution or layer.get('resolution_m') != resolution
            or freeze(layer.get('dimensions_xyz')) != freeze(dims) or layer.get('origin_container') != origin
            or record.get('origin_xy_container') != origin[:2]
            or record.get('floor_z_container') != floor or record.get('ceiling_z_container') != ceiling
            or any(len(record[k]) != nx or any(len(row) != ny for row in record[k])
                   for k in ('state', 'surface_z_container', 'confidence'))
            or (volume is not None and (volume.dimensions_xyz != tuple(dims)
                or volume.resolution_m != resolution or volume.origin_container != tuple(origin)
                or any(len(v) != nx*ny*nz for v in (
                    volume.states, volume.active, volume.evidence_sources))))):
        raise ValueError('ELEVATION_GRID_MISMATCH')
    columns = elevation_columns(layer, nx*ny, floor, ceiling)
    if hashlib.sha256(columns).hexdigest() != layer.get('evidence_digest'):
        raise ValueError('CROSS_LAYER_REVISION_MISMATCH')


@dataclass(frozen=True)
class ConfirmedSurface:
    record_json: bytes
    surface_cdr: bytes
    confirmation_json: bytes

    @property
    def identity(self):
        return hashlib.sha256(self.record_json + self.confirmation_json).hexdigest()

    def record(self):
        return json.loads(self.record_json)

    def confirmation(self):
        """The capture-time metadata (additive measured channel lives here)."""
        return json.loads(self.confirmation_json)


class ConfirmedSurfaceStore:
    """Latest typed and confirmation messages only; asynchronous order is OK."""
    def __init__(self, *, confirmation_required=False):
        # Node resolves the map owner's require_confirmed_map parameter by a
        # read-only parameter query. A default "confirmed" flag with that gate
        # disabled cannot authorize committed geometry after placement.
        self._confirmation_required = bool(confirmation_required)
        self._lock = Lock()
        self._typed = None
        self._confirmation = None
        self._typed_version = None
        self._confirmation_version = None

    def set_confirmation_required(self, required):
        with self._lock:
            self._confirmation_required = bool(required)

    def invalidate(self):
        with self._lock:
            self._typed = None
            self._confirmation = None
            # Retain version watermarks so delayed old messages cannot revive it.

    def update_typed(self, admitted_record, cdr):
        # Caller must first pass surface_from_message / validate_surface.
        encoded = freeze(admitted_record)
        if not cdr:
            raise ValueError('typed surface CDR required')
        with self._lock:
            version = (admitted_record['scene_revision'], admitted_record['geometry_hash'],
                       int(admitted_record['map_revision']))
            if (self._typed_version is not None and version[:2] == self._typed_version[:2]
                    and version[2] < self._typed_version[2]):
                return
            self._typed_version = version
            self._typed = (encoded, bytes(cdr))

    def update_confirmation(self, legacy_surface):
        encoded = freeze(legacy_surface)
        with self._lock:
            version = (legacy_surface['geometry_hash'], int(legacy_surface['map_revision']),
                       int(legacy_surface.get('change_token', 0)))
            if (self._confirmation_version is not None and version[0] == self._confirmation_version[0]
                    and version[1:] < self._confirmation_version[1:]):
                return
            self._confirmation_version = version
            self._confirmation = encoded

    def current(self):
        with self._lock:
            if self._typed is None or self._confirmation is None:
                return None
            encoded, cdr = self._typed
            confirmation = self._confirmation
        surface, legacy = json.loads(encoded), json.loads(confirmation)
        if any(k in legacy for k in ('elevation_stats_v1', 'elevation_evidence_digest', 'elevation_config')):
            require_elevation_binding(surface, legacy)
        # release_integrated alone can be a planned-box commit with no live
        # observation. It is not enough, even if confirmation is disabled.
        if int(legacy.get('placed_count', 0)) > 0 and not self._confirmation_required:
            return None
        if (legacy.get('map_source') != 'measured' or
                legacy.get('occupancy_confirmed') is not True or
                type(legacy.get('acquisition_stamp_ns')) is not int or
                legacy['acquisition_stamp_ns'] <= 0 or
                legacy.get('pending_changes') != []):
            return None
        if (surface.get('map_revision') != legacy.get('map_revision') or
                surface.get('geometry_hash') != legacy.get('geometry_hash') or
                surface.get('frame_id') != 'container_link' or
                legacy.get('frame') != 'container_local'):
            return None
        # Do not join same-labelled but different cell data. v1 "height" is
        # above floor; v2 surface_z is relative to container origin.
        if surface.get('state') != legacy.get('state'):
            return None
        heights = legacy.get('height')
        tops = surface.get('surface_z_container')
        if not isinstance(heights, list) or not isinstance(tops, list) or len(heights) != len(tops):
            return None
        floor = surface.get('floor_z_container')
        if not isinstance(floor, (int, float)):
            return None
        for r, (height_row, top_row) in enumerate(zip(heights, tops)):
            if len(height_row) != len(top_row):
                return None
            for c, (height, top) in enumerate(zip(height_row, top_row)):
                if surface['state'][r][c] == 'unknown':
                    if top is not None:
                        return None
                elif (not isinstance(height, (int, float)) or
                      not isinstance(top, (int, float)) or abs(top-floor-height) > 1e-9):
                    return None
        return ConfirmedSurface(encoded, cdr, confirmation)
