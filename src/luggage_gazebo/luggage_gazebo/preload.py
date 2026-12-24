"""Build a synthetic G1 physics world from frozen, neutral C2 data before sensing."""
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from scipy.spatial.transform import Rotation

from luggage_description.box_catalog_utils import default_box_catalog_path
from luggage_description.container_geometry import contains_oriented_box, descriptor_from_scene_config
from luggage_description.runtime_profile import load_profile
from luggage_description.scene_tf_config_utils import (
    default_scene_tf_config_path, gazebo_container_model, load_scene_tf_config, origin_in_world,
)


ARRIVALS = ('inch20', 'carryon')
_FIRST_TASK = {'F0': 'floor', 'F1': 'floor', 'F2': 'stack'}


def _sha(raw):
    return hashlib.sha256(raw).hexdigest()


def _numbers(values):
    return ' '.join(str(float(v)) for v in values)


def append_box(world, name, body, pose, *, static=False):
    model = ET.SubElement(world, 'model', name=name)
    ET.SubElement(model, 'static').text = 'true' if static else 'false'
    ET.SubElement(model, 'pose').text = _numbers(pose)
    link = ET.SubElement(model, 'link', name='body')
    inertial = ET.SubElement(link, 'inertial')
    ET.SubElement(inertial, 'mass').text = str(body['mass_kg'])
    ET.SubElement(inertial, 'pose').text = _numbers([*body['center_of_mass_body'], 0, 0, 0])
    inertia = ET.SubElement(inertial, 'inertia')
    for key, index in zip(('ixx', 'ixy', 'ixz', 'iyy', 'iyz', 'izz'), (0, 1, 2, 4, 5, 8)):
        ET.SubElement(inertia, key).text = str(body['inertia_body'][index])
    for kind in ('visual', 'collision'):
        part = ET.SubElement(link, kind, name=kind)
        geometry = ET.SubElement(part, 'geometry')
        ET.SubElement(ET.SubElement(geometry, 'box'), 'size').text = _numbers(body['dimensions'])
        if kind == 'collision':
            friction = ET.SubElement(ET.SubElement(part, 'surface'), 'friction')
            ode = ET.SubElement(friction, 'ode')
            for field in ('mu', 'mu2'):
                ET.SubElement(ode, field).text = str(body['friction'])


def base_world(scene):
    """Load the installed Gazebo world and its active-scene container model."""
    translation, rpy = origin_in_world(scene)
    share = Path(get_package_share_directory('luggage_gazebo'))
    root = ET.parse(share / 'worlds/airport_loading.sdf').getroot()
    world = root.find('world')
    container = gazebo_container_model(scene)
    models = Path(get_package_share_directory('luggage_description')) / 'models'
    model = ET.parse(models / container / 'model.sdf').find('model')
    if model.get('name') != container or model.findtext('static') != 'true':
        raise ValueError('PRELOAD_CONTAINER_MISMATCH')
    ET.SubElement(model, 'pose').text = _numbers([*translation, *rpy])
    world.append(model)
    return root, world


def initial_world(data, layout, scene):
    """Return an SDF containing the container and all freely moving old boxes at tick zero."""
    hull = descriptor_from_scene_config(scene)
    translation, rpy = origin_in_world(scene)
    rotation = Rotation.from_euler('xyz', rpy)
    expected = data['scene']
    expected_rotation = expected['world_from_container']['quaternion_xyzw']
    if (expected['geometry_descriptor'] != hull.descriptor()
            or expected['world_from_container']['translation'] != list(translation)
            or len(expected_rotation) != 4
            or not all(math.isclose(x, y, abs_tol=1e-12, rel_tol=0.)
                       for x, y in zip(expected_rotation, rotation.as_quat()))):
        raise ValueError('PRELOAD_SCENE_MISMATCH')
    root, world = base_world(scene)

    bounds = []
    boxes = data['fixtures'][layout]['old_boxes']
    if len(boxes) != (0 if layout == 'F0' else 2):
        raise ValueError('PRELOAD_BODY_COUNT')
    for index, old in enumerate(boxes, 1):
        body = data['bodies'][old['body']]
        size = body['dimensions']
        center = old['center_container']
        orientation = Rotation.from_quat(old['quaternion_xyzw_container'])
        roll, pitch, yaw = orientation.as_euler('xyz')
        if (max(abs(roll), abs(pitch), abs(math.sin(2*yaw))) > 1e-9
                or abs(center[2]-size[2]/2-hull.floor_z) > 1e-9
                or not contains_oriented_box(hull, center, size, yaw)):
            raise ValueError('PRELOAD_BODY_OUTSIDE_FLOOR')
        half = abs(orientation.as_matrix()) @ size / 2
        if any(all(abs(a-b) < h+k-1e-9 for a, b, h, k in zip(center, c, half, other))
               for c, other in bounds):
            raise ValueError('PRELOAD_OVERLAP')
        bounds.append((center, half))
        position_world = rotation.apply(center) + translation
        angles_world = (rotation * orientation).as_euler('xyz')
        append_box(world, f'g1_fixture_{index}', body, [*position_world, *angles_world])
    return ET.tostring(root, encoding='utf-8', xml_declaration=True)


def _g1_fixture(spec, manifest, scene_path):
    """Resolve the same pinned layout and scene at staging and launch."""
    fields = {'schema', 'layout', 'first_task', 'arrivals', 'c2_sha256'}
    if not isinstance(spec, dict) or spec.get('schema') not in ('gazebo-preload-v1', 'gazebo-preload-v2'):
        raise ValueError('PRELOAD_CASE_INVALID')
    if spec['schema'] == 'gazebo-preload-v2':
        fields.add('scene_sha256')
    if set(spec) != fields:
        raise ValueError('PRELOAD_CASE_FIELDS')
    layout = spec['layout']
    if (layout not in _FIRST_TASK
            or spec['first_task'] != _FIRST_TASK[layout] or spec['arrivals'] != list(ARRIVALS)):
        raise ValueError('PRELOAD_CASE_INVALID')
    neutral = manifest.read_bytes()
    if _sha(neutral) != spec['c2_sha256']:
        raise ValueError('PRELOAD_C2_DIGEST')
    data = json.loads(neutral)
    fixture = data['fixtures'][layout]
    if (data['schema'] != 'packing.fixtures.v1' or data['frame_id'] != 'container_link'
            or data['units'] != 'SI' or fixture['new_body'] != ARRIVALS[0]
            or fixture['actions'][0]['expected'] != 'stable_' + spec['first_task']):
        raise ValueError('PRELOAD_C2_MISMATCH')
    # V1 keeps the recorded C2 world. V2 reuses only its container-local layout and hull.
    binding = None
    if spec['schema'] == 'gazebo-preload-v2':
        binding = manifest.with_name('g1_scene.json').read_bytes()
        site = json.loads(binding)
        if site['c2_sha256'] != spec['c2_sha256'] or site['sha256'] != spec['scene_sha256']:
            raise ValueError('PRELOAD_SCENE_MISMATCH')
        data['scene'] = dict(data['scene'], sha256=site['sha256'],
                             world_from_container=site['world_from_container'])
    if _sha(scene_path.read_bytes()) != data['scene']['sha256']:
        raise ValueError('PRELOAD_SCENE_MISMATCH')
    return data, neutral, binding


def freeze_preload(selector, manifest, profile, folder):
    """Validate a G1 selector and persist the isolated reset world and scoring inputs."""
    raw = Path(selector).read_bytes()
    spec = json.loads(raw)
    settings = load_profile(profile)
    if (settings.get('world_sdf') or settings.get('size_mode', 'catalog') != 'catalog'
            or str(settings.get('eval_declared_size', False)).lower() not in ('false', '0', 'off', 'no')):
        raise ValueError('PRELOAD_PROFILE_CONFLICT')
    scene_path = Path(settings.get('scene_tf_config') or default_scene_tf_config_path())
    catalog = Path(settings.get('box_catalog_config') or default_box_catalog_path())
    manifest = Path(manifest)
    data, neutral, binding = _g1_fixture(spec, manifest, scene_path)
    if spec['c2_sha256'] != manifest.with_suffix('.sha256').read_text().split()[0]:
        raise ValueError('PRELOAD_C2_DIGEST')
    if _sha(catalog.read_bytes()) != data['catalog']['sha256']:
        raise ValueError('PRELOAD_CATALOG_MISMATCH')
    layout = spec['layout']
    fixture = data['fixtures'][layout]
    sdf = initial_world(data, layout, load_scene_tf_config(str(scene_path)))
    folder = Path(folder)
    folder.mkdir(exist_ok=False)
    world = folder / (_sha(sdf) + '.sdf')
    world.write_bytes(sdf)
    (folder / 'selector.json').write_bytes(raw)
    (folder / 'manifest.json').write_bytes(neutral)
    if binding is not None:
        (folder / 'g1_scene.json').write_bytes(binding)
    return dict(spec, provenance='C2 synthetic', selector_sha256=_sha(raw),
                scene_sha256=data['scene']['sha256'], catalog_sha256=data['catalog']['sha256'],
                world=str(world), world_sha256=_sha(sdf), old_count=len(fixture['old_boxes']))


def verify_preload_world(path, config):
    """Verify the private SDF before omitting the normal runtime container spawn."""
    path = Path(path)
    raw = path.read_bytes()
    if path.stem != _sha(raw) or config['world_sdf']:
        raise ValueError('PRELOAD_WORLD_MISMATCH')
    scene_path = Path(config['scene_tf_config'])
    try:
        spec = json.loads(path.with_name('selector.json').read_bytes())
        stack14 = (isinstance(spec, dict) and spec.get('schema') == 'stack14-case-v1'
                   and path.with_name('fixture.json').is_file())
        if not stack14:
            data, _, _ = _g1_fixture(spec, path.with_name('manifest.json'), scene_path)
            if initial_world(data, spec['layout'], load_scene_tf_config(scene_path)) != raw:
                raise ValueError('PRELOAD_WORLD_MISMATCH')
            return
    except FileNotFoundError as error:
        raise ValueError('PRELOAD_INPUT_MISSING') from error
    scene = load_scene_tf_config(scene_path)
    model = gazebo_container_model(scene)
    containers = ET.fromstring(raw).findall(f"./world/model[@name='{model}']")
    xyz, rpy = origin_in_world(scene)
    if (len(containers) != 1 or containers[0].findtext('static') != 'true'
            or containers[0].findtext('pose') != _numbers([*xyz, *rpy])):
        raise ValueError('PRELOAD_CONTAINER_MISMATCH')
