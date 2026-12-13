"""Independent synthetic target checks. No policy observations or motion authority."""
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from luggage_description.box_catalog_utils import load_box_catalog
from luggage_description.container_geometry import contains_oriented_box, descriptor_from_scene_config
from luggage_description.scene_tf_config_utils import load_scene_tf_config, origin_in_world
from luggage_packing.horizontal_contact_support import HorizontalContactSupport
from luggage_packing.placement_geometry import rotation

from ..cases.archive import digest


ROOT = Path(__file__).resolve().parents[3]


def checked_hull(manifest):
    """Check the original C2 scene and catalog even after the deployment moves."""
    scene = manifest['scene']
    scene_path = Path(__file__).resolve().parents[1] / 'fixtures/scene_tf_c2.yaml'
    catalog_path = ROOT / manifest['catalog']['path']
    if (digest(scene_path.read_bytes()) != scene['sha256']
            or digest(catalog_path.read_bytes()) != manifest['catalog']['sha256']):
        raise ValueError('C2_SOURCE_DRIFT')
    config = load_scene_tf_config(scene_path)
    hull = descriptor_from_scene_config(config)
    xyz, rpy = origin_in_world(config)
    transform = scene['world_from_container']
    if (hull.descriptor() != scene['geometry_descriptor'] or transform['translation'] != xyz
            or not np.allclose(rotation(transform['quaternion_xyzw']),
                               Rotation.from_euler('xyz', rpy).as_matrix(), atol=1e-12, rtol=0)):
        raise ValueError('C2_SCENE_MISMATCH')
    entries = load_box_catalog(catalog_path)['box_catalog']
    catalog = {row['id']: row for row in entries}
    for key, body in manifest['bodies'].items():
        if (catalog[key]['size'] != body['dimensions'] or catalog[key]['mass_kg'] != body['mass_kg']
                or body['contact_geometry'] != 'box'):
            raise ValueError('C2_BODY_MISMATCH')
    return hull


def measure_errors(fixture, bodies, fitted):
    if set(fitted) != {b['id'] for b in fixture['old_boxes']}:
        raise ValueError('C2_OBJECT_SET_MISMATCH')
    errors = {}
    for box in fixture['old_boxes']:
        actual = fitted[box['id']]['rigid_body']
        if actual is None:
            raise ValueError('C2_UNDERDETERMINED')
        delta = (Rotation.from_quat(actual['quaternion_xyzw_container']).inv()
                 * Rotation.from_quat(box['quaternion_xyzw_container']))
        size = np.asarray(bodies[box['body']]['dimensions'])
        center = np.asarray(box['center_container'])
        errors[box['id']] = dict(center_m=float(np.linalg.norm(center - actual['center_container'])),
                                 max_edge_m=float(np.max(abs(size - actual['dimensions']))),
                                 angle_deg=float(np.degrees(delta.magnitude())))
    return errors


def _bounds(hull, center, dimensions, quaternion):
    """The six fixtures use upright quarter turns and align to a 5 mm lattice."""
    axes = rotation(quaternion)
    if not np.allclose(axes, axes.round(), atol=1e-10) or axes[2, 2] < .999999:
        raise ValueError('C2_NON_ORTHOGONAL_FIXTURE')
    spans = abs(axes.round()) @ dimensions
    if not contains_oriented_box(hull, center, spans):
        raise ValueError('C2_OUTSIDE_HULL')
    return np.asarray(center), spans


def _support(hull, obstacles, target):
    # This scoring-only grid contains synthetic truth. Every obstacle sits on
    # the floor. No cell is exported to the production observation interface.
    resolution = .005
    shape = round(hull.length / resolution), round(hull.width / resolution)
    origin = np.array([-hull.half_x, -hull.half_y])
    heights = np.zeros(shape)
    for center, spans in obstacles:
        if abs(center[2] - spans[2]/2 - hull.floor_z) > 1e-9:
            raise ValueError('C2_BASE_NOT_ON_FLOOR')
        edges = (center[:2] - origin + np.array([-.5, .5])[:, None] * spans[:2]) / resolution
        if not np.allclose(edges, edges.round(), atol=1e-8, rtol=0):
            raise ValueError('C2_OFF_GRID_OBSTACLE')
        (x0, y0), (x1, y1) = edges.round().astype(int)
        if heights[x0:x1, y0:y1].any():
            raise ValueError('C2_OVERLAPPING_BASES')
        heights[x0:x1, y0:y1] = spans[2]
    surface = dict(height=heights, state=np.where(heights > 0, 'occupied', 'free'),
                   resolution=resolution, origin_local=origin, nx=shape[0], ny=shape[1])
    model = HorizontalContactSupport(surface)
    center, spans = target
    bottom = float(center[2] - spans[2]/2 - hull.floor_z)
    check = model.evaluate(center[:2], spans[:2], bottom, min_support_ratio=1.)
    return dict(bottom_above_floor_m=bottom, support_ratio=float(check['support_ratio']),
                reason=check['reason'])


def check_targets(hull, name, fixture, bodies):
    """Check first targets and evaluate the next target in isolated F3 branches."""
    old = [_bounds(hull, b['center_container'], bodies[b['body']]['dimensions'],
                   b['quaternion_xyzw_container']) for b in fixture['old_boxes']]
    incoming = bodies[fixture['new_body']]['dimensions']
    checks = {}
    for action in fixture['actions']:
        q = action['quaternion_xyzw_container']
        target = _bounds(hull, action['target_center_container'], incoming, q)
        offset = rotation(q) @ fixture['tool_offset_body']
        path = action['tool_path']
        if len(path) < 2 or any(b['t_s'] <= a['t_s'] for a, b in zip(path, path[1:])):
            raise ValueError('C2_TOOL_PATH_TIME')
        for pose in path:
            release = _bounds(hull, pose['center_container'] - offset, incoming, q)
        velocity = ((np.asarray(path[-1]['center_container']) - path[-2]['center_container'])
                    / (path[-1]['t_s'] - path[-2]['t_s']))
        if not np.allclose(release[0] - target[0], [0, 0, .01], atol=1e-9, rtol=0):
            raise ValueError('C2_RELEASE_OFFSET')
        first = _support(hull, old, target)
        checks[action['id']] = row = dict(first=first, release_center_container=release[0].tolist(),
                                           release_velocity_container=velocity.tolist())
        if name == 'F4':
            if first['reason'] != 'insufficient_support' or first['bottom_above_floor_m'] < .05:
                raise ValueError('C2_EXPECTED_UNSUPPORTED')
        elif first['reason'] or (first['bottom_above_floor_m'] > 1e-9) != (name == 'F2'):
            raise ValueError('C2_BAD_FIRST_TARGET')
        if name == 'F5':
            neighbor, size = old[0]
            gap = neighbor[0] - release[0][0] - (size[0] + incoming[0])/2
            lateral = abs(neighbor[1] - release[0][1])
            if not (velocity[0] > 0 and 0 < gap < .01 and 0 < lateral < (size[1]+incoming[1])/2):
                raise ValueError('C2_EXPECTED_OFF_CENTER_PUSH')
        if name == 'F3':
            nxt = _bounds(hull, fixture['next_target_center_container'],
                          bodies[fixture['next_body']]['dimensions'],
                          fixture['next_quaternion_xyzw_container'])
            row['next'] = _support(hull, [*old, target], nxt)
            if _support(hull, old, nxt)['reason']:
                raise ValueError('C2_NEXT_INITIALLY_BLOCKED')
    if name == 'F3' and {k: v['next']['reason'] for k, v in checks.items()} != {
            'open': None, 'blocked': 'edge_occupied_overlap'}:
        raise ValueError('C2_NEXT_BRANCH_MISMATCH')
    return checks
