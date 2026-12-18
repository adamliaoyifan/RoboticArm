"""Stack14 private-world and production parser behavior, without starting Gazebo."""

import copy
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

import pytest
from ament_index_python.packages import get_package_share_directory
from scipy.spatial.transform import Rotation

from luggage_description.container_geometry import contains_oriented_box, descriptor_from_scene_config
from luggage_description.scene_tf_config_utils import default_scene_tf_config_path, load_scene_tf_config, origin_in_world
from luggage_gazebo.preload import verify_preload_world
from luggage_gazebo.stack14_preload import case_boxes, initial_world
import simulation


CONFIG = Path(__file__).parent / 'config'
FIXTURE = json.loads((CONFIG / 'stack14_fixture.json').read_bytes())
PROFILE = Path(get_package_share_directory('luggage_gazebo')) / 'config/joint_operation.profile.yaml'


def _models(raw):
    return [model for model in ET.fromstring(raw).findall('./world/model')
            if model.get('name', '').startswith('stack14_')]


def test_case_e_shifts_each_column_together():
    original = case_boxes(FIXTURE, 'D')
    shifted = case_boxes(FIXTURE, 'E')
    for column, expected_shift in enumerate((0.008, -0.006, 0.005)):
        for row in range(4):
            index = row * 3 + column
            assert shifted[index]['id'] == original[index]['id']
            assert shifted[index]['pos'][1] - original[index]['pos'][1] == pytest.approx(expected_shift)


def test_fixture_depth_follows_shifted_aperture_plane():
    scene = load_scene_tf_config()
    shifted_scene = copy.deepcopy(scene)
    corners = shifted_scene['container']['opening']['aperture']['corners']
    for corner in corners:
        corner[0] += 0.02
    original = _models(initial_world(FIXTURE, 'B', scene))[0]
    shifted = _models(initial_world(FIXTURE, 'B', shifted_scene))[0]
    original_center = [float(value) for value in original.findtext('pose').split()[:3]]
    shifted_center = [float(value) for value in shifted.findtext('pose').split()[:3]]
    direction = Rotation.from_euler('xyz', origin_in_world(scene)[1]).apply([0.02, 0.0, 0.0])
    assert shifted_center == pytest.approx([a + b for a, b in zip(original_center, direction)])


@pytest.mark.parametrize('damage', ['reversed', 'tilted'])
def test_fixture_refuses_misoriented_aperture(damage):
    scene = load_scene_tf_config()
    corners = scene['container']['opening']['aperture']['corners']
    if damage == 'reversed':
        for corner in corners:
            corner[0] += 1.49
    else:
        corners[0][0] += 0.01
    with pytest.raises(ValueError, match='STACK14_APERTURE_ORIENTATION'):
        initial_world(FIXTURE, 'B', scene)


@pytest.mark.parametrize('case,count', [('A', 0), ('B', 1), ('C', 4), ('D', 12), ('E', 12), ('F', 12), ('G', 10)])
@pytest.mark.parametrize('dynamic', [False, True])
def test_preloaded_world_has_expected_bodies_and_physical_parameters(tmp_path, case, count, dynamic):
    from luggage_gazebo.stack14_preload import freeze_stack14
    receipt = freeze_stack14(CONFIG / f'stack14_{case.lower()}.json',
                             CONFIG / 'stack14_fixture.json', PROFILE, tmp_path / 'world', dynamic=dynamic)
    world = Path(receipt['world'])
    verify_preload_world(world, {'world_sdf': '', 'scene_tf_config': default_scene_tf_config_path()})
    assert receipt['old_count'] == count
    models = _models(world.read_bytes())
    assert len(models) == count
    assert len({model.get('name') for model in models}) == count
    assert all(model.findtext('static') == ('false' if dynamic else 'true') for model in models)
    assert all(float(model.findtext('link/inertial/mass')) > 0 for model in models)
    assert all(float(model.findtext('link/inertial/inertia/ixx')) > 0 for model in models)
    if case == 'B':
        model = models[0]
        assert model.get('name') == 'stack14_Base_03'
        # Base_03 is offset from the door, negative-Y wall and inner floor.
        translation, rpy = origin_in_world(load_scene_tf_config())
        center = (-.745 + .105 + .63/2, -.985 + .08 + .40/2, .53 + .30/2)
        expected = Rotation.from_euler('xyz', rpy).apply(center) + translation
        assert [float(x) for x in model.findtext('pose').split()[:3]] == pytest.approx(expected, abs=1e-5)
        assert model.findtext('link/visual/geometry/box/size') == '0.63 0.4 0.3'
    if case == 'D':
        assert [float(x) for x in models[-3].findtext('link/visual/geometry/box/size').split()] == [.53, .33, .21]
    if case == 'F':
        assert [float(x) for x in models[-3].findtext('link/visual/geometry/box/size').split()] == [.53, .33, .24]


@pytest.mark.parametrize('dynamic', [False, True])
def test_frozen_g_keeps_ten_d_models_unchanged(tmp_path, dynamic):
    from luggage_gazebo.stack14_preload import freeze_stack14

    def frozen_models(case):
        receipt = freeze_stack14(CONFIG / f'stack14_{case}.json', CONFIG / 'stack14_fixture.json',
                                 PROFILE, tmp_path / case, dynamic=dynamic)
        return {model.get('name'): ET.tostring(model)
                for model in _models(Path(receipt['world']).read_bytes())}

    expected = frozen_models('d')
    del expected['stack14_Base_12'], expected['stack14_Base_11']
    actual = frozen_models('g')
    assert 'stack14_Base_06' in actual
    assert actual == expected


@pytest.mark.parametrize('damage,error', [
    ('duplicate', 'STACK14_FIXTURE_MISMATCH'),
    ('floor', 'STACK14_UNSUPPORTED'),
    ('overlap', 'STACK14_OVERLAP'),
    ('wall', 'STACK14_OUTSIDE_HULL'),
    ('support', 'STACK14_UNSUPPORTED'),
    ('scene', 'STACK14_FIXTURE_MISMATCH'),
])
def test_invalid_physical_fixture_is_refused(damage, error):
    fixture = copy.deepcopy(FIXTURE)
    boxes = fixture['boxes']
    if damage == 'duplicate':
        boxes[1]['id'] = boxes[0]['id']
    elif damage == 'floor':
        boxes[0]['pos'][2] = 0.01
    elif damage == 'overlap':
        boxes[1]['pos'] = boxes[0]['pos']
    elif damage == 'wall':
        boxes[0]['pos'][0] = -0.01
    elif damage == 'support':
        boxes[3]['pos'][2] += 0.02
    else:
        fixture['scene_geometry_hash'] = '0'*64
    with pytest.raises(ValueError, match=error):
        initial_world(fixture, 'D', load_scene_tf_config())


def test_world_round_trip_hull_and_static_dynamic_equivalence(tmp_path):
    from luggage_gazebo.stack14_preload import freeze_stack14
    scene = load_scene_tf_config()
    hull = descriptor_from_scene_config(scene)
    translation, rpy = origin_in_world(scene)
    rotation = Rotation.from_euler('xyz', rpy)
    worlds = []
    for dynamic in (False, True):
        receipt = freeze_stack14(CONFIG / 'stack14_d.json', CONFIG / 'stack14_fixture.json',
                                 PROFILE, tmp_path / str(dynamic), dynamic=dynamic)
        world = Path(receipt['world'])
        checked = subprocess.run(['ign', 'sdf', '-k', str(world)], capture_output=True,
                                 text=True, env=dict(os.environ, SDF_PATH=str(Path(get_package_share_directory('luggage_gazebo')) / 'models')),
                                 timeout=10)
        assert checked.returncode == 0 and 'Valid.' in checked.stdout, checked.stderr
        worlds.append(_models(world.read_bytes()))
    for original, moving, reference in zip(*worlds, FIXTURE['boxes']):
        assert original.get('name') == moving.get('name') == 'stack14_' + reference['id']
        assert original.findtext('link/inertial/mass') == moving.findtext('link/inertial/mass')
        assert ET.tostring(original.find('link/inertial/inertia')) == ET.tostring(moving.find('link/inertial/inertia'))
        world_pose = [float(value) for value in original.findtext('pose').split()]
        center = rotation.inv().apply([world_pose[axis] - translation[axis] for axis in range(3)])
        size = [float(value) for value in original.findtext('link/collision/geometry/box/size').split()]
        expected_center = [-hull.half_x + reference['pos'][0] + reference['dims'][0]/2,
                           -hull.half_y + reference['pos'][1] + reference['dims'][1]/2,
                           hull.floor_z + reference['pos'][2] + reference['dims'][2]/2]
        assert center == pytest.approx(expected_center, abs=1e-6)
        assert contains_oriented_box(hull, center, size)


def test_changed_fixture_bytes_are_refused_before_world_write(tmp_path):
    from luggage_gazebo.stack14_preload import freeze_stack14
    altered = tmp_path / 'altered.json'
    altered.write_bytes((CONFIG / 'stack14_fixture.json').read_bytes() + b' ')
    with pytest.raises(ValueError, match='STACK14_CASE_INVALID'):
        freeze_stack14(CONFIG / 'stack14_d.json', altered, PROFILE, tmp_path / 'world')
    assert not (tmp_path / 'world').exists()


def _preflight(monkeypatch, output, case='D', flags=(), survey=CONFIG / 'entry_survey_v2.json'):
    argv = ['simulation.py', '--evidence', str(output), '--semantic-deps', 'unused',
            '--build-receipt', 'unused', '--start',
            '--entry-survey-config', str(survey)]
    if case:
        argv.extend(['--stack14-case', case])
    argv.extend(flags)
    monkeypatch.setattr(sys, 'argv', argv)
    monkeypatch.setattr(simulation, 'residuals', lambda: ['owned by test'])
    status = simulation.main()
    return status, json.loads((output / 'manifest.json').read_bytes())


@pytest.mark.parametrize('case,count', [('D', 12), ('G', 10)])
@pytest.mark.parametrize('flags', [('--entry-survey-only',), (), ('--box-count', '2'), ('--stack14-dynamic',)])
def test_production_parser_freezes_case_without_driver_truth(tmp_path, monkeypatch, flags, case, count):
    status, manifest = _preflight(monkeypatch, tmp_path / 'run', case=case, flags=flags)
    assert status == 75 and manifest['nodes_started'] == 0
    assert manifest['stack14_case']['case'] == case
    assert manifest['stack14_case']['old_count'] == count
    assert manifest['stack14_case']['dynamic'] == ('--stack14-dynamic' in flags)
    assert 'preload_case' not in manifest
    command = simulation.client_command('/runtime', '/driver', start=True, box_count=2,
                                        map_initialization='observed-only',
                                        entry_survey_config=CONFIG / 'entry_survey_v2.json')
    assert all('stack14' not in str(item).lower() and 'Base_' not in str(item) for item in command)
    assert '--first-placement-task' not in command


@pytest.mark.parametrize('flags', [('--map-initialization', 'declared-empty'),
                                    ('--eval-declared-size',), ('--box-count', '3'),
                                    ('--occupancy-backend', 'grid_g')])
def test_incompatible_stack14_mode_is_refused_before_launch(tmp_path, monkeypatch, flags):
    if flags[0] in ('--map-initialization', '--occupancy-backend'):
        with pytest.raises(SystemExit) as error:
            _preflight(monkeypatch, tmp_path / 'run', flags=flags)
        assert error.value.code == 2
    else:
        status, manifest = _preflight(monkeypatch, tmp_path / 'run', flags=flags)
        assert status == 2 and manifest['nodes_started'] == 0
        assert 'stack14_case' not in manifest


@pytest.mark.parametrize('flags', [('--stack14-dynamic',),
                                    ('--stack14-case', 'D', '--preload-case', str(CONFIG / 'preload_f1.json'))])
def test_stack14_parser_rejects_missing_or_conflicting_selector(tmp_path, monkeypatch, flags):
    with pytest.raises(SystemExit) as error:
        _preflight(monkeypatch, tmp_path / 'run', case=None, flags=flags)
    assert error.value.code == 2


@pytest.mark.parametrize('source', ['rgbd', 'rgbd_lidar'])
@pytest.mark.parametrize('via_profile', [False, True])
def test_stack14_refuses_depth_in_occupancy(tmp_path, monkeypatch, source, via_profile):
    if via_profile:
        profile = tmp_path / 'profile.yaml'
        profile.write_text(f'runtime:\n  operation_o_sources: {source}\n')
        flags = ('--profile-config', str(profile))
    else:
        flags = ('--observation-sources', source)
    status, manifest = _preflight(monkeypatch, tmp_path / 'run', case='G', flags=flags)
    assert status == 2 and manifest['nodes_started'] == 0
    assert 'STACK14_REQUIRES_LIDAR_ONLY_OCC' in manifest['exception']
    assert 'stack14_case' not in manifest


def test_g_entry_survey_only_preflight_freezes_two_view_lidar_policy(tmp_path, monkeypatch):
    from luggage_sim_runtime.entry_survey import EntrySurveySettings
    source = CONFIG / 'entry_survey_two_views.json'
    settings = EntrySurveySettings.from_record(json.loads(source.read_bytes()))
    assert settings.schema == 'uld_entry_survey_v2' and settings.max_views == 2
    assert settings.strict_per_view_evidence and settings.prefer_surface_views
    profile = tmp_path / 'two_views.profile.yaml'
    profile.write_text('runtime:\n  operation_o_sources: lidar\n'
                       '  operation_lidar_require_settled: false\n')
    status, manifest = _preflight(monkeypatch, tmp_path / 'run', case='G',
        survey=source, flags=('--entry-survey-only', '--profile-config', str(profile)))
    assert status == 75 and manifest['nodes_started'] == 0
    assert manifest['outcome'] == 'QUEUED_FOREIGN_SIM'
    receipt = manifest['entry_survey_config']
    assert Path(receipt['path']).read_bytes() == source.read_bytes()
    assert receipt['sha256'] == hashlib.sha256(source.read_bytes()).hexdigest()
    assert receipt['max_views'] == settings.max_views == 2
    assert receipt['total_budget_s'] == settings.total_budget_s == 600.
    assert manifest['stack14_case']['case'] == 'G'
    assert manifest['capture_contract']['selected_sources'] == 'lidar'
    assert manifest['observation_sources_override'] is None
