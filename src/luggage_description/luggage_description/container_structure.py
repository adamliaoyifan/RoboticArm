"""Deployment structural boxes, separate from the convex usable-space hull.

This module has no ROS, sensor or simulator dependencies. Projection is an
offline/configuration operation, never candidate work. Nominal boxes receive
their declared metrology uncertainty once; voxel overlap is conservative.
"""
from dataclasses import dataclass
import hashlib
import json
import math

import numpy as np

from luggage_description.container_geometry import contains_point, normalize_descriptor
from luggage_description.cargo_grid_contract import MAX_VOLUME_CELLS


def canonical_json(record):
    return json.dumps(record, sort_keys=True, separators=(',', ':'), allow_nan=False)


def _digest(value):
    return (isinstance(value, str) and len(value) == 64
            and all(c in '0123456789abcdef' for c in value))


def _vector(value, size, name):
    if (not isinstance(value, (list, tuple)) or len(value) != size
            or any(isinstance(v, bool) or not isinstance(v, (int, float))
                   or not math.isfinite(v) for v in value)):
        raise ValueError('INVALID_STRUCTURE_'+name)
    return tuple(float(v) for v in value)


@dataclass(frozen=True)
class StructuralBox:
    name: str
    center_container: tuple
    dimensions: tuple
    quaternion_xyzw: tuple
    uncertainty_m: float

    @classmethod
    def from_record(cls, record):
        if set(record) != {'name', 'center_container', 'dimensions',
                           'quaternion_xyzw', 'uncertainty_m'}:
            raise ValueError('INVALID_STRUCTURE_BOX_FIELDS')
        center = _vector(record['center_container'], 3, 'CENTER')
        dimensions = _vector(record['dimensions'], 3, 'DIMENSIONS')
        quaternion = _vector(record['quaternion_xyzw'], 4, 'QUATERNION')
        uncertainty = record['uncertainty_m']
        if (not isinstance(record['name'], str) or not record['name'].strip()
                or min(dimensions) <= 0 or abs(sum(v*v for v in quaternion)-1.) > 1e-8
                or isinstance(uncertainty, bool) or not isinstance(uncertainty, (int, float))
                or not math.isfinite(uncertainty) or uncertainty < 0):
            raise ValueError('INVALID_STRUCTURE_BOX')
        return cls(record['name'], center, dimensions, quaternion, float(uncertainty))

    def rotation(self):
        x, y, z, w = self.quaternion_xyzw
        return np.array(((1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)),
                         (2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)),
                         (2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y))))


@dataclass(frozen=True)
class ContainerStructure:
    """One container instance, one authoritative source and nominal box set."""
    record_json: str
    boxes: tuple

    @property
    def sha256(self):
        return hashlib.sha256(self.record_json.encode()).hexdigest()

    @classmethod
    def from_record(cls, record):
        fields = {'schema', 'frame_id', 'length_unit', 'container_instance_id',
                  'geometry_hash', 'source_kind', 'source_sha256', 'boxes'}
        if (set(record) != fields or record['schema'] != 'uld_structure_v1'
                or record['frame_id'] != 'container_link' or record['length_unit'] != 'm'
                or record['source_kind'] not in ('cad', 'metrology')
                or not isinstance(record['container_instance_id'], str)
                or not record['container_instance_id'].strip()
                or not _digest(record['geometry_hash']) or not _digest(record['source_sha256'])
                or not isinstance(record['boxes'], list) or not 1 <= len(record['boxes']) <= 256):
            raise ValueError('INVALID_CONTAINER_STRUCTURE')
        boxes = tuple(StructuralBox.from_record(b) for b in record['boxes'])
        if len({b.name for b in boxes}) != len(boxes):
            raise ValueError('DUPLICATE_STRUCTURE_BOX')
        return cls(canonical_json(record), boxes)


def _intersects(center, rotation, half, cell_center, cell_half):
    """15-axis separating-axis test: oriented structure box versus grid cell."""
    delta = center-cell_center
    absolute = np.abs(rotation)
    tolerance = 1e-12
    if np.any(np.abs(delta) > cell_half+absolute@half+tolerance):
        return False
    if np.any(np.abs(rotation.T@delta) > half+absolute.T@cell_half+tolerance):
        return False
    for axis in range(3):
        for local in range(3):
            cross = np.cross(np.eye(3)[axis], rotation[:, local])
            if (abs(delta@cross) > cell_half@np.abs(cross)
                    + half@np.abs(rotation.T@cross)+tolerance):
                return False
    return True


def project_structure(model, descriptor, resolution_m):
    """Export once for the owner; downstream motion consumes these same cells.

    Grid origin Z is container-absolute. Dimensions contain sizes only. No
    execution safety margin is included here, only source-model uncertainty.
    """
    hull = normalize_descriptor(descriptor)
    descriptor = hull.descriptor()
    source = json.loads(model.record_json)
    if source['geometry_hash'] != descriptor['geometry_hash']:
        raise ValueError('STRUCTURE_GEOMETRY_MISMATCH')
    if (isinstance(resolution_m, bool) or not isinstance(resolution_m, (int, float))
            or not math.isfinite(resolution_m) or resolution_m <= 0):
        raise ValueError('INVALID_STRUCTURE_RESOLUTION')
    origin = np.array((-descriptor['length']/2, -descriptor['width']/2, descriptor['floor_z']))
    sizes = (descriptor['length'], descriptor['width'],
             descriptor['ceiling_z']-descriptor['floor_z'])
    shape = np.array([math.ceil(v/resolution_m) for v in sizes], dtype=int)
    if min(shape) <= 0 or math.prod(map(int, shape)) > MAX_VOLUME_CELLS:
        raise ValueError('STRUCTURE_GRID_LIMIT')
    cells = set()
    for box in model.boxes:
        center, rotation = np.array(box.center_container), box.rotation()
        half = np.array(box.dimensions)/2+box.uncertainty_m
        extent = np.abs(rotation)@half
        begin = np.maximum(0, np.floor((center-extent-origin)/resolution_m).astype(int)-1)
        end = np.minimum(shape, np.ceil((center+extent-origin)/resolution_m).astype(int)+1)
        for z in range(begin[2], end[2]):
            for y in range(begin[1], end[1]):
                for x in range(begin[0], end[0]):
                    point = origin+(np.array((x, y, z))+.5)*resolution_m
                    if _intersects(center, rotation, half, point, np.full(3, resolution_m/2)):
                        # Match native active-cell semantics at the hull boundary.
                        if contains_point(hull, point):
                            cells.add((x, y, z))
    return dict(schema='uld_structure_grid_v1', frame_id='container_link',
                model_json=model.record_json, model_sha256=model.sha256,
                geometry_hash=source['geometry_hash'], container_instance_id=source['container_instance_id'],
                resolution_m=float(resolution_m), origin_container=origin.tolist(),
                dimensions_xyz=shape.tolist(), cells=[list(c) for c in sorted(cells)])


def main():
    """Export deployment input without importing any simulator or ROS module."""
    import argparse
    from pathlib import Path
    import yaml

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', required=True, help='Deployment uld_structure_v1 JSON')
    parser.add_argument('--geometry', required=True, help='Owner geometry export YAML')
    parser.add_argument('--resolution-m', required=True, type=float)
    parser.add_argument('--out', required=True)
    args = parser.parse_args()
    envelope = yaml.safe_load(Path(args.geometry).read_bytes())
    descriptor_json = envelope['descriptor_json']
    if (envelope['schema'] != 'uld_geometry_export_v1'
            or hashlib.sha256(descriptor_json.encode()).hexdigest() != envelope['descriptor_sha256']):
        raise ValueError('OBSERVER_GEOMETRY_ARTIFACT_CORRUPT')
    model = ContainerStructure.from_record(json.loads(Path(args.model).read_bytes()))
    projection = project_structure(model, json.loads(descriptor_json), args.resolution_m)
    encoded = canonical_json(projection).encode()+b'\n'
    with Path(args.out).open('xb') as output:
        output.write(encoded)
    print(canonical_json(dict(structure_sha256=hashlib.sha256(encoded).hexdigest(),
                              model_sha256=model.sha256, cells=len(projection['cells']))))


if __name__ == '__main__':
    main()
