from copy import deepcopy
import math

import pytest

from fixed_base_cases import DEPLOY, cases, scene_for, station, validate_cases
from luggage_description import scene_tf_config_utils as tf


@pytest.fixture
def config():
    return tf.load_scene_tf_config(DEPLOY)


def relative_poses(scene):
    poses = station(scene)
    base_yaw = poses['base_world'][1][2]
    for key in ('platform_world', 'pickup_world', 'container_world'):
        xyz, rpy = poses[key]
        yield from tf.xyz_world_to_base_link(scene, xyz)
        yield math.remainder(rpy[2] - base_yaw, 2*math.pi)


def test_rigid_world_change_preserves_relative_poses(config):
    original = deepcopy(config)
    scene = scene_for(config, dict(base_y_m=.1, platform_y_m=-.1),
                      dict(xy_platform_top=[.08, -.05], yaw_rad=.24))
    assert config == original
    moved = deepcopy(scene)
    yaw = 1.2
    c, s = math.cos(yaw), math.sin(yaw)
    for entry in [moved['pedestal'], moved['pickup_platform'],
                  *[t for t in moved['static_transforms'] if t['parent'] == 'world']]:
        x, y, z = entry['translation']
        entry['translation'] = [c*x-s*y+1., s*x+c*y-.2, z+.07]
        entry['rotation_rpy'][2] += yaw
    assert list(relative_poses(moved)) == pytest.approx(list(relative_poses(scene)), abs=1e-12)
    moved['pickup_source']['translation'][0] += .1
    assert list(relative_poses(moved)) != pytest.approx(list(relative_poses(scene)))


@pytest.mark.parametrize('roll', [.03, math.pi])
def test_nonlevel_hull_rejected(config, roll):
    tf_entry = next(t for t in config['static_transforms'] if t['child'] == 'container_link')
    tf_entry['rotation_rpy'][0] = roll
    with pytest.raises(ValueError, match='horizontal|inverted'):
        list(cases(config))


@pytest.mark.parametrize('key', ['case_id', 'layout_id', 'sequence_id', 'run_id'])
def test_duplicate_and_cross_split_ids(config, key):
    rows = list(cases(config))
    blind = next(row for row in rows if row['split'] == 'holdout')
    blind[key] = rows[0][key]
    with pytest.raises(ValueError, match='duplicate|leakage'):
        validate_cases(rows, config)


@pytest.mark.parametrize('alias', ['layout', 'order'])
def test_renamed_group_cannot_cross_split(config, alias):
    rows = list(cases(config))
    blind = [r for r in rows if r['split'] == 'holdout'][:3]
    for row, dev in zip(blind, rows):
        if alias == 'layout':
            row['layout'] = dev['layout']
            row['inputs']['station'] = station(scene_for(config, row['layout'], row['inputs']['arrival']))
        else:
            row['size_id'] = dev['size_id']
            row['inputs']['box'] = dev['inputs']['box']
    with pytest.raises(ValueError, match='split leakage'):
        validate_cases(rows, config)


def test_mid_run_layout_change_rejected(config):
    rows = list(cases(config))
    row = rows[1]
    row['layout']['base_y_m'] += .02
    row['inputs']['station'] = station(scene_for(config, row['layout'], row['inputs']['arrival']))
    with pytest.raises(ValueError, match='layout changed'):
        validate_cases(rows, config)


@pytest.mark.parametrize('fault', ['axis swap', 'mass', 'contact', 'rotated footprint', 'floating',
                                   'below floor', 'chamfer', 'overlap', 'future box', 'joint count'])
def test_invalid_fixture_rejected(config, fault):
    rows = list(cases(config))
    inputs = rows[0]['inputs']
    box = inputs['box']
    load = rows[1]['inputs']['occupancy']
    if fault == 'axis swap':
        box['dimensions_wdh'][:2] = [.4, .55]
    elif fault == 'mass':
        box['mass_kg'] = 8.
    elif fault == 'contact':
        box['contact_offset_box_m'][2] = .25
    elif fault == 'rotated footprint':
        inputs['arrival'] = dict(xy_platform_top=[.2, 0.], yaw_rad=math.pi/4)
        inputs['station'] = station(scene_for(config, rows[0]['layout'], inputs['arrival']))
    elif fault == 'floating':
        load['supports'][0]['lower_container'][2] += .01
    elif fault == 'below floor':
        load['supports'][0]['lower_container'][2] = 0.
    elif fault == 'chamfer':
        load['blocked'][0]['upper_container'][1] = .94
    elif fault == 'overlap':
        load['supports'][1]['lower_container'][0] -= .01
    elif fault == 'future box':
        inputs['next'] = rows[1]['inputs']['box']
    elif fault == 'joint count':
        inputs['start_joints_rad'].append(0.)
    with pytest.raises(ValueError):
        validate_cases(rows, config)


def test_controls_change_actual_fixture_or_supply_injection(config):
    rows = {row['case_id']: row for row in cases(config)}
    controls = {r['control']['kind']: r for r in rows.values() if r['control']}
    assert controls['missing_frame']['inputs']['observation']['frame'] is None
    stale = controls['stale_map']['inputs']['observation']
    assert stale['map_revision'] < stale['required_revision']
    assert controls['timeout']['inputs']['budget_s'] == 0.
    blocked = controls['no_solution']['inputs']['occupancy']['blocked'][0]
    for _, y, z in tf.container_opening_aperture_corners_in_container(config):
        assert all(blocked['lower_container'][i] <= a <= blocked['upper_container'][i]
                   for i, a in [(1, y), (2, z)])
    collision = controls['collision']['inputs']
    x, y, z = collision['station']['pickup_world'][0]
    assert collision['obstacle_center_world'] == [x, y, z+collision['box']['dimensions_wdh'][2]/2]
    mismatch = controls['platform_mismatch']
    left = rows[mismatch['control']['reuse_from']]['inputs']['station']
    right = mismatch['inputs']['station']
    assert left['pickup_world'][0] == pytest.approx(right['pickup_world'][0])
    assert left['platform_world'] != right['platform_world']
    assert controls['certificate_mismatch']['control']['replace_trajectory_knot_ns'] > 0
    assert controls['interval_overrun']['control']['required_to_available_ratio'] > 1.
