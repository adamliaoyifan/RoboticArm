"""Private Stack14 SDF fixtures. No fixture geometry enters the operation driver."""

import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from scipy.spatial.transform import Rotation

from luggage_description.container_geometry import (
    contains_oriented_box, descriptor_from_scene_config, opening_inward_datum,
)
from luggage_description.runtime_profile import load_profile
from luggage_description.scene_tf_config_utils import (
    container_opening_aperture_corners_in_container, default_scene_tf_config_path,
    load_scene_tf_config, origin_in_world,
)
from luggage_gazebo.preload import append_box, base_world, verify_preload_world


SOURCE_BLOB = '33639451166b256158584b06990652110aa5d6d0'
NORMALIZED_FIXTURE_SHA256 = 'c8552a3c7e85181a27a5f93ac9ee6548a04a4004e629a743419ced2d360c701d'
COUNTS = {'A': 0, 'B': 1, 'C': 4, 'D': 12, 'E': 12, 'F': 12, 'G': 10}


def _digest(raw):
    return hashlib.sha256(raw).hexdigest()


def case_boxes(fixture, case):
    """Return independent preloaded box records in door/negative-Y/floor coordinates."""
    boxes = fixture['boxes']
    if case == 'A':
        selected = []
    elif case == 'B':
        selected = [boxes[0]]
    elif case == 'C':
        selected = boxes[::3]
    elif case == 'G':
        selected = [box for box in boxes if box['id'] not in ('Base_12', 'Base_11')]
    else:
        selected = boxes
    result = [{'id': box['id'], 'dims': list(box['dims']), 'pos': list(box['pos'])}
              for box in selected]
    if case == 'E':
        for index, box in enumerate(result):
            box['pos'][1] += (0.008, -0.006, 0.005)[index % 3]
    if case == 'F':
        for box, height, offset_y in zip(result[-3:], (0.24, 0.225, 0.25), (0.02, -0.015, 0.015)):
            box['dims'][2] = height
            box['pos'][1] += offset_y
    return result


def _body(size):
    """Uniform rigid box assumptions shared by static and dynamic SDF variants."""
    width, depth, height = size
    mass = 100.0 * width * depth * height
    return {'dimensions': size, 'mass_kg': mass, 'center_of_mass_body': (0, 0, 0),
            'inertia_body': (mass * (depth*depth + height*height) / 12, 0, 0,
                             0, mass * (width*width + height*height) / 12, 0,
                             0, 0, mass * (width*width + depth*depth) / 12),
            'friction': 0.45}


def _validated_boxes(fixture, case, scene, hull):
    if (set(fixture) != {'schema', 'source', 'scene_geometry_hash', 'origin', 'boxes'}
            or fixture['schema'] != 'stack14-preloaded-v1'
            or fixture['source'].get('git_blob') != SOURCE_BLOB
            or fixture['scene_geometry_hash'] != hull.geometry_hash
            or fixture['origin'] != 'door plane / negative-Y inner wall / floor'
            or len(fixture['boxes']) != 12 or len({box['id'] for box in fixture['boxes']}) != 12
            or fixture['boxes'][0]['id'] != 'Base_03'):
        raise ValueError('STACK14_FIXTURE_MISMATCH')
    boxes = case_boxes(fixture, case)
    if len(boxes) != COUNTS[case]:
        raise ValueError('STACK14_COUNT_MISMATCH')
    corners = container_opening_aperture_corners_in_container(scene)
    datum, inward = opening_inward_datum(hull, corners)
    configured_corners = (scene.get('container', {}).get('opening', {})
                          .get('aperture', {}).get('corners') or corners)
    if (inward != (1.0, 0.0, 0.0) or datum[0] >= 0.0
            or any(abs(corner[0] - datum[0]) > 1e-8 for corner in configured_corners)):
        raise ValueError('STACK14_APERTURE_ORIENTATION')
    placed = []
    for box in boxes:
        if (set(box) != {'id', 'dims', 'pos'} or not isinstance(box['id'], str)
                or not box['id'].startswith('Base_') or len(box['dims']) != 3
                or len(box['pos']) != 3):
            raise ValueError('STACK14_BOX_INVALID')
        size = [float(value) for value in box['dims']]
        offset = [float(value) for value in box['pos']]
        if any(not math.isfinite(value) for value in size + offset) or any(value <= 0 for value in size):
            raise ValueError('STACK14_BOX_INVALID')
        minimum = (datum[0] + offset[0], -hull.half_y + offset[1], hull.floor_z + offset[2])
        center = tuple(minimum[axis] + size[axis]/2 for axis in range(3))
        if not contains_oriented_box(hull, center, size):
            raise ValueError('STACK14_OUTSIDE_HULL')
        for prior, prior_size, _ in placed:
            if all(abs(center[axis] - prior[axis]) < (size[axis] + prior_size[axis])/2 - 1e-9
                   for axis in range(3)):
                raise ValueError('STACK14_OVERLAP')
        if minimum[2] > hull.floor_z + 1e-8:
            supported = False
            for lower, lower_size, _ in placed:
                lower_top = lower[2] + lower_size[2]/2
                if abs(minimum[2] - lower_top) > 1e-8:
                    continue
                overlap_x = max(0, min(minimum[0] + size[0], lower[0] + lower_size[0]/2)
                                - max(minimum[0], lower[0] - lower_size[0]/2))
                overlap_y = max(0, min(minimum[1] + size[1], lower[1] + lower_size[1]/2)
                                - max(minimum[1], lower[1] - lower_size[1]/2))
                if overlap_x * overlap_y >= 0.9 * size[0] * size[1]:
                    supported = True
                    break
            if not supported:
                raise ValueError('STACK14_UNSUPPORTED')
        placed.append((center, size, box['id']))
    return placed


def initial_world(fixture, case, scene, *, dynamic=False):
    hull = descriptor_from_scene_config(scene)
    placed = _validated_boxes(fixture, case, scene, hull)
    root, world = base_world(scene)
    translation, rpy = origin_in_world(scene)
    rotation = Rotation.from_euler('xyz', rpy)
    for center, size, identifier in placed:
        world_center = rotation.apply(center) + translation
        append_box(world, 'stack14_' + identifier, _body(size),
                   [*world_center, *rpy], static=not dynamic)
    return ET.tostring(root, encoding='utf-8', xml_declaration=True)


def freeze_stack14(selector, fixture_path, profile, folder, *, dynamic=False):
    raw = Path(selector).read_bytes()
    spec = json.loads(raw)
    fixture_raw = Path(fixture_path).read_bytes()
    if (not isinstance(spec, dict) or set(spec) != {'schema', 'case', 'fixture_sha256'}
            or spec['schema'] != 'stack14-case-v1' or spec['case'] not in COUNTS
            or spec['fixture_sha256'] != _digest(fixture_raw)
            or _digest(fixture_raw) != NORMALIZED_FIXTURE_SHA256):
        raise ValueError('STACK14_CASE_INVALID')
    settings = load_profile(profile)
    if (settings.get('world_sdf') or settings.get('size_mode', 'catalog') != 'catalog'
            or str(settings.get('eval_declared_size', False)).lower() not in ('false', '0', 'off', 'no')):
        raise ValueError('STACK14_PROFILE_CONFLICT')
    scene_path = Path(settings.get('scene_tf_config') or default_scene_tf_config_path())
    scene = load_scene_tf_config(str(scene_path))
    sdf = initial_world(json.loads(fixture_raw), spec['case'], scene, dynamic=dynamic)
    folder = Path(folder)
    folder.mkdir(exist_ok=False)
    world = folder / (_digest(sdf) + '.sdf')
    world.write_bytes(sdf)
    (folder / 'selector.json').write_bytes(raw)
    (folder / 'fixture.json').write_bytes(fixture_raw)
    verify_preload_world(world, {'world_sdf': '', 'scene_tf_config': str(scene_path)})
    return {'case': spec['case'], 'dynamic': dynamic, 'old_count': COUNTS[spec['case']],
            'selector_sha256': _digest(raw), 'fixture_sha256': _digest(fixture_raw),
            'source_git_blob': SOURCE_BLOB, 'scene_sha256': _digest(scene_path.read_bytes()),
            'world': str(world), 'world_sha256': _digest(sdf)}
