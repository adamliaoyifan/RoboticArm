"""Analytic projection controls; all geometry here is a synthetic fixture."""
import copy
import hashlib
import math

import pytest

from luggage_description.container_geometry import normalize_descriptor
from luggage_description.container_structure import ContainerStructure, project_structure


@pytest.fixture
def descriptor():
    return normalize_descriptor(dict(schema_version=1, frame_id='container_link',
        length=1., width=1., floor_z=.53, ceiling_z=1.53)).descriptor()


def model_record(descriptor):
    return dict(schema='uld_structure_v1', frame_id='container_link', length_unit='m',
                container_instance_id='synthetic-control', geometry_hash=descriptor['geometry_hash'],
                source_kind='metrology', source_sha256=hashlib.sha256(b'synthetic fixture').hexdigest(),
                boxes=[dict(name='rib', center_container=[.05, .05, .98],
                            dimensions=[.02, .02, .02], quaternion_xyzw=[0, 0, 0, 1],
                            uncertainty_m=0.)])


def test_exact_interior_cell_and_absolute_floor(descriptor):
    model = ContainerStructure.from_record(model_record(descriptor))
    result = project_structure(model, descriptor, .1)
    assert result['origin_container'] == [-.5, -.5, .53]
    assert result['dimensions_xyz'] == [10, 10, 10]
    assert result['cells'] == [[5, 5, 4]]
    assert result['model_sha256'] == model.sha256


def test_uncertainty_is_applied_once(descriptor):
    record = model_record(descriptor)
    record['boxes'][0]['uncertainty_m'] = .041
    result = project_structure(ContainerStructure.from_record(record), descriptor, .1)
    assert len(result['cells']) == 27
    assert [3, 5, 4] not in result['cells']


def test_rotated_rib_uses_obb_not_its_entire_aabb(descriptor):
    record = model_record(descriptor)
    record['boxes'][0].update(center_container=[0., 0., 1.03], dimensions=[.7, .02, .02],
                             quaternion_xyzw=[0, 0, math.sin(math.pi/8), math.cos(math.pi/8)])
    cells = project_structure(ContainerStructure.from_record(record), descriptor, .1)['cells']
    assert [3, 3, 4] in cells and [6, 6, 5] in cells
    assert [3, 6, 4] not in cells  # Inside AABB, outside actual rotated rib.


@pytest.mark.parametrize('mutation', ['simulator', 'frame', 'quaternion', 'negative_size', 'nan', 'duplicate'])
def test_bad_authority_or_geometry_refused(descriptor, mutation):
    record = copy.deepcopy(model_record(descriptor))
    if mutation == 'simulator': record['source_kind'] = 'gazebo'
    if mutation == 'frame': record['frame_id'] = 'world'
    if mutation == 'quaternion': record['boxes'][0]['quaternion_xyzw'] = [0, 0, 0, 2]
    if mutation == 'negative_size': record['boxes'][0]['dimensions'][0] = -.1
    if mutation == 'nan': record['boxes'][0]['uncertainty_m'] = float('nan')
    if mutation == 'duplicate': record['boxes'].append(copy.deepcopy(record['boxes'][0]))
    with pytest.raises(ValueError): ContainerStructure.from_record(record)


def test_wrong_hull_refused(descriptor):
    record = model_record(descriptor)
    record['geometry_hash'] = 'a'*64
    with pytest.raises(ValueError, match='STRUCTURE_GEOMETRY_MISMATCH'):
        project_structure(ContainerStructure.from_record(record), descriptor, .1)


def test_airport_asset_reproduces_cad_and_installed_grid():
    import json
    from pathlib import Path
    import runpy

    import numpy as np
    import yaml
    from ament_index_python.packages import get_package_share_directory
    from luggage_description.container_geometry import descriptor_from_scene_config
    from luggage_description.scene_tf_config_utils import load_scene_tf_config

    root = Path(__file__).resolve().parents[1]
    derive = runpy.run_path(str(root/'scripts/derive_airport_structure.py'))
    config = Path(get_package_share_directory('luggage_description'))/'config'
    asset = config/'airport_container_real.structure.json'
    assert asset.read_bytes() == (root/'config'/asset.name).read_bytes()
    record = json.loads(asset.read_bytes())
    assert record == derive['derive']()
    descriptor = descriptor_from_scene_config(load_scene_tf_config(config/'scene_tf_deploy_update.yaml'))
    projection = project_structure(ContainerStructure.from_record(record), descriptor.descriptor(), .02)
    cells = set(map(tuple, projection['cells']))
    assert len(cells) == 7473
    assert projection['dimensions_xyz'] == [75, 99, 80]
    assert {y for x,y,z in cells if x == 0 and z == 25 and y < 90} == {69,70,71}
    assert all((x,y,25) in cells for x in [73,74] for y in [46,47,48])
    assert (0,83,6) in cells and (0,83,15) not in cells
    # CAD vertices on both ends of the extrusion are inside the XY
    # footprint of row 71 even with zero source uncertainty.
    raw = (derive['CAD']/'realcontainer.STL').read_bytes()
    cfg = yaml.safe_load((derive['CAD']/'config/real_container_gazebo.yaml').read_bytes())
    points = derive['components'](raw, cfg['mesh_align_rpy'])[39]
    lower = np.array(projection['origin_container']) + np.array([0,71,0])*.02
    inside = points[((points[:,:2] > lower[:2]) & (points[:,:2] < lower[:2]+.02)).all(1)]
    assert inside[:,2].min() < lower[2] and inside[:,2].max() > 2.
