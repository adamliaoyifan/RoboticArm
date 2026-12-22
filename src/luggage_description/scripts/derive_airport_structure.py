"""Reproduce the simulation P3 asset from the original binary CAD export.

Run from the source checkout and redirect stdout to the reviewed config file.
Component IDs refer to connected components in lexicographic STL vertex order.
This tool is offline only. No scene mesh or simulator input enters the observer.
"""
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.sparse import coo_matrix, csgraph
from scipy.spatial.transform import Rotation
import yaml

from luggage_description.container_geometry import descriptor_from_scene_config
from luggage_description.scene_tf_config_utils import load_scene_tf_config


DESCRIPTION = Path(__file__).resolve().parents[1]
CAD = DESCRIPTION.parent/'pointcloud'


def anchor(vertices):
    # Same bottom 10 mm bounding rectangle and floor as generate_real_container_gazebo.
    floor = vertices[:, 2].min()
    bottom = vertices[vertices[:, 2] <= floor + .01, :2]
    return vertices - np.r_[(bottom.min(0) + bottom.max(0))/2, min(floor, 0.)]


def components(raw, rpy):
    records = np.frombuffer(raw, offset=84, dtype=[
        ('normal', '<f4', 3), ('vertices', '<f4', (3, 3)), ('attribute', '<u2')])
    vertices, faces = np.unique(records['vertices'].reshape(-1, 3), axis=0, return_inverse=True)
    vertices = anchor(Rotation.from_euler('xyz', rpy).apply(anchor(vertices.astype(float))))
    edges = (faces.ravel(), np.roll(faces.reshape(-1, 3), 1, axis=1).ravel())
    count, labels = csgraph.connected_components(
        coo_matrix((np.ones(faces.size), edges), shape=(len(vertices),)*2), directed=False)
    if count != 43:
        raise ValueError('CAD_COMPONENTS_CHANGED')
    return [vertices[labels == i] for i in range(count)]


def derive():
    cfg = yaml.safe_load((CAD/'config/real_container_gazebo.yaml').read_bytes())
    raw = (CAD/cfg['input_stl']).read_bytes()
    scene = load_scene_tf_config(str(DESCRIPTION/'config/scene_tf_deploy_update.yaml'))
    hull = descriptor_from_scene_config(scene)
    # P3 covers members entering the cargo band (through 2.000 m). Headers
    # and roof rails start at 2.077 m, entirely above it.
    parts = components(raw, cfg['mesh_align_rpy'])
    boxes = []

    def add(name, points, *, roll=0):
        rotation = Rotation.from_euler('x', roll, degrees=True)
        local = rotation.inv().apply(points)
        low, high = local.min(0), local.max(0)
        # Round to micrometres. One micrometre covers centre and half-size rounding.
        boxes.append(dict(name=name, center_container=rotation.apply((low+high)/2).round(6).tolist(),
                          dimensions=(high-low).round(6).tolist(),
                          quaternion_xyzw=rotation.as_quat().tolist(), uncertainty_m=1e-6))

    # The full extrusions include both flanges of each T-slot profile.
    add('door_right_jamb', parts[39])
    add('door_sill_bracket', parts[41])
    add('door_diagonal', parts[40], roll=45)
    add('back_diagonal', parts[14], roll=45)
    add('diagonal_cross_rail', parts[24], roll=45)
    add('side_lower_rail', parts[25])
    add('side_middle_rail', parts[27])
    add('side_sheet', parts[19])
    sheet = parts[18]
    # Separate the folded return at the top from the thin inclined panel.
    add('diagonal_sheet', sheet[(sheet[:, 1]-sheet[:, 2]) > .080], roll=45)
    add('diagonal_return', sheet[sheet[:, 1] > .96])

    # Keep only uprights from the two welded frames. The bottom of each
    # extrusion can extend below the floor, outside the projection domain.
    outer, middle = parts[11:13]
    for end, side in [('door', outer[:, 0] < 0), ('back', outer[:, 0] > 0)]:
        add(end+'_post', outer[side & (outer[:, 1] > 0)])
    add('back_center_rib', middle[middle[:, 0] > 0])
    return dict(schema='uld_structure_v1', frame_id='container_link', length_unit='m',
                container_instance_id=cfg['model_name'], geometry_hash=hull.geometry_hash,
                source_kind='cad', source_sha256=hashlib.sha256(raw).hexdigest(), boxes=boxes)


if __name__ == '__main__':
    print(json.dumps(derive(), indent=2))
