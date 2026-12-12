"""A sealed map and its provenance at a single decision point.

Arrays are bytes so a caller cannot modify a shared case through a NumPy view.
The metadata accessor returns a fresh JSON value. No pickle or live defaults.
"""
from dataclasses import dataclass, fields
from hashlib import sha256
import io
import json
import math
from pathlib import Path

import numpy as np


SCHEMA = 'packing_case_v1'
VOLUME_ARRAYS = ('states', 'active', 'evidence_sources')


def canonical(value):
    return json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()


def digest(raw):
    return sha256(raw).hexdigest()


def _observer_digest(source, hull, surface, volume, arrays):
    """Mirror luggage_mapping.observer.assemble_snapshot without importing ROS."""
    fields = ('frame_id', 'height_datum', 'origin_xy_container', 'resolution_m',
              'floor_z_container', 'ceiling_z_container', 'surface_z_container', 'state', 'confidence')
    content = dict(schema='observer_planning_content_v2', descriptor=hull,
                   config_digest=source['config_digest'], surface={k: surface[k] for k in fields})
    if volume['cargo_geometry_json']:
        content['cargo_geometry'] = volume['cargo_geometry_json']
        content['evidence_sources'] = arrays['evidence_sources'].ravel().tolist()
    # The observer hashes inactive cells as 3 before splitting out the active mask.
    states = np.where(arrays['active'], arrays['states'], 3)
    return digest(canonical(content) + states.tobytes())


@dataclass(frozen=True)
class PackingCase:
    header_json: bytes
    record_json: bytes
    confirmation_json: bytes
    surface_cdr: bytes
    states: bytes
    active: bytes
    evidence_sources: bytes
    prepare_request_cdr: bytes = b''

    @property
    def metadata(self):
        return json.loads(self.header_json)

    def arrays(self):
        shape = self.metadata['volume']['dimensions_xyz'][::-1]
        arrays = {}
        for field in fields(self):
            if field.name == 'header_json':
                continue
            array = np.frombuffer(getattr(self, field.name), dtype=np.uint8)
            if field.name in VOLUME_ARRAYS and array.size:
                array = array.reshape(shape)
            arrays[field.name] = array
        return arrays

    def checksums(self):
        return {f.name: digest(getattr(self, f.name)) for f in fields(self)}

    def __post_init__(self):
        if any(type(getattr(self, f.name)) is not bytes for f in fields(self)):
            raise TypeError('CASE_IMMUTABLE_BYTES_REQUIRED')
        header = self.metadata
        if header.get('schema') != SCHEMA:
            raise ValueError('CASE_VERSION_MISMATCH')
        if (any(not isinstance(header.get(k), str) or not header[k].strip()
                for k in ('case_id', 'session'))
                or type(header.get('tick')) is not int or header['tick'] < 0):
            raise ValueError('CASE_IDENTITY_INVALID')
        source = header['source']
        surface = json.loads(self.record_json)
        confirmation = json.loads(self.confirmation_json)
        bound = confirmation.get('observer_source', confirmation.get('source'))
        if (source != bound or header['epoch'] != source['epoch']
                or surface['epoch'] != source['epoch']
                or header['revision'] != source['map_revision']
                or header['clock_domain'] != source['clock_domain']
                or any(surface[k] != source[k] for k in (
                    'map_revision', 'scene_revision', 'geometry_hash', 'validity_generation'))):
            raise ValueError('CASE_SOURCE_MISMATCH')
        if digest(canonical(header['scene'])) != header['scene_sha256']:
            raise ValueError('CASE_SCENE_MISMATCH')

        volume = header['volume']
        hull = confirmation['geometry_descriptor']
        floor, ceiling = hull['floor_z'], hull['ceiling_z']
        size = [hull['length'], hull['width'], ceiling - floor]
        origin = [-size[0] / 2, -size[1] / 2, floor]
        resolution = volume['resolution_m']
        if (surface['frame_id'] != 'container_link' or surface['height_datum'] != 'container_origin'
                or surface['length_unit'] != 'm' or hull['frame_id'] != 'container_link'
                or hull['geometry_hash'] != source['geometry_hash']
                or header['scene'].get('geometry_descriptor', hull) != hull
                or surface['floor_z_container'] != floor or surface['ceiling_z_container'] != ceiling
                or volume['origin_container'] != origin or surface['origin_xy_container'] != origin[:2]
                or surface['resolution_m'] != resolution or not resolution > 0 or min(size) <= 0
                or confirmation['inner_size'] != size):
            raise ValueError('CASE_COORDINATE_MISMATCH')
        dims = [math.ceil(length / resolution) for length in size]
        count = math.prod(dims)
        if (volume['dimensions_xyz'] != dims or len(self.states) != count
                or len(self.active) != count or len(self.evidence_sources) not in (0, count)
                or any(len(surface[k]) != dims[0] or any(len(row) != dims[1] for row in surface[k])
                       for k in ('state', 'surface_z_container', 'confidence'))):
            raise ValueError('CASE_GRID_MISMATCH')
        arrays = self.arrays()
        states, active = arrays['states'], arrays['active']
        if np.any(states > 2) or np.any(active > 1) or np.any((active == 0) & (states != 0)):
            raise ValueError('CASE_INVALID_CELL')
        if source['producer'] == 'observer':
            content = _observer_digest(source, hull, surface, volume, arrays)
            if content != source['content_sha256'] or content != surface.get('content_digest'):
                raise ValueError('CASE_OBSERVER_CONTENT_MISMATCH')


def write_case(path: Path, case: PackingCase):
    """Publish the checksummed manifest last. An existing capture is never replaced."""
    path = Path(path)
    path.mkdir(parents=True, exist_ok=False)
    payload = path / 'map.npz'
    np.savez_compressed(payload, **case.arrays())
    body = {'header': case.metadata, 'map_sha256': digest(payload.read_bytes())}
    identity = digest(canonical(body))
    (path / 'manifest.json').write_bytes(canonical(dict(body, sha256=identity)) + b'\n')
    return identity


def read_case(path: Path) -> PackingCase:
    path = Path(path)
    body = json.loads((path / 'manifest.json').read_bytes())
    identity = body.pop('sha256')
    raw = (path / 'map.npz').read_bytes()
    if digest(canonical(body)) != identity or digest(raw) != body['map_sha256']:
        raise ValueError('CASE_CHECKSUM_MISMATCH')
    with np.load(io.BytesIO(raw), allow_pickle=False) as archive:
        arrays = {name: archive[name] for name in archive.files}
    if any(a.dtype != np.uint8 for a in arrays.values()):
        raise ValueError('CASE_UINT8_REQUIRED')
    case = PackingCase(canonical(body['header']), **{k: v.tobytes() for k, v in arrays.items()})
    if {k: v.shape for k, v in case.arrays().items()} != {k: v.shape for k, v in arrays.items()}:
        raise ValueError('CASE_GRID_MISMATCH')
    return case
