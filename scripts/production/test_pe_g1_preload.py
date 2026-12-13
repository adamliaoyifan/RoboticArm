"""Preflight reaches the production queue boundary without starting a server."""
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

from luggage_description.scene_tf_config_utils import default_scene_tf_config_path, load_scene_tf_config, origin_in_world
from luggage_gazebo.preload import freeze_preload, initial_world, verify_preload_world
import simulation


CONFIG = Path(__file__).parent / 'config'
C2 = CONFIG.parents[2] / 'research/packing_newton/fixtures/manifest.json'
FROZEN_SCENE = C2.with_name('scene_tf_c2.yaml')
SHARE = Path(get_package_share_directory('luggage_gazebo'))
PROFILE = SHARE / 'config/joint_operation.profile.yaml'


def preflight(monkeypatch, folder, selector=None, *, survey_only=False, flags=()):
    argv = ['simulation.py', '--evidence', str(folder), '--semantic-deps', 'unused',
            '--build-receipt', 'unused', '--start', '--observation-sources', 'lidar',
            '--entry-survey-config', str(CONFIG / 'entry_survey_v2.json')]
    if selector:
        argv.extend(['--preload-case', str(selector)])
    argv.extend(['--entry-survey-only'] if survey_only else ['--box-count', '2'])
    monkeypatch.setattr(sys, 'argv', [*argv, *flags])
    monkeypatch.setattr(simulation, 'residuals', lambda: ['test queue owner'])
    status = simulation.main()
    return status, json.loads((folder / 'manifest.json').read_bytes())


@pytest.mark.parametrize('layout,count,target', [('f0', 0, 'floor'), ('f1', 2, 'floor'), ('f2', 2, 'stack')])
def test_production_preflight_builds_resettable_world(tmp_path, monkeypatch, layout, count, target):
    first = None
    for survey_only in (False, True):
        output = tmp_path / str(survey_only)
        status, result = preflight(monkeypatch, output, CONFIG / f'preload_{layout}.json', survey_only=survey_only)
        assert status == 75 and result['nodes_started'] == 0
        case = result['preload_case']
        assert case['old_count'] == count and case['first_task'] == target
        assert case['arrivals'] == ['inch20', 'carryon']
        world = Path(case['world'])
        raw = world.read_bytes()
        if first is None:
            first = raw
        assert raw == first
        verify_preload_world(world, {'world_sdf': '', 'scene_tf_config': default_scene_tf_config_path()})
        sdf = ET.fromstring(raw)
        assert len(sdf.findall("./world/model[@name='airport_container_real']")) == 1
        models = [m for m in sdf.findall('./world/model') if m.get('name').startswith('g1_fixture_')]
        assert len(models) == count
        assert case['scene_sha256'] == hashlib.sha256(Path(default_scene_tf_config_path()).read_bytes()).hexdigest()
        assert (world.parent / 'manifest.json').read_bytes() == C2.read_bytes()
        translation, rpy = origin_in_world(load_scene_tf_config())
        expected = {'f0': [], 'f1': [(-.48, -.22), (.48, -.22)], 'f2': [(.04, -.4), (.04, 0.)]}
        for model, (x, y) in zip(models, expected[layout]):
            assert model.findtext('static') == 'false'
            pose = [float(v) for v in model.findtext('pose').split()]
            center_world = Rotation.from_euler('xyz', rpy).apply([x, y, .655]) + translation
            assert pose[:3] == pytest.approx(center_world, abs=1e-9)
            assert float(model.findtext('link/inertial/mass')) == 8.
            for shape in ('visual', 'collision'):
                assert model.findtext(f'link/{shape}/geometry/box/size') == '0.55 0.4 0.25'
        checked = subprocess.run(['ign', 'sdf', '-k', str(world)], capture_output=True, text=True,
                                env=dict(os.environ, SDF_PATH=str(SHARE / 'models')), timeout=10)
        assert checked.returncode == 0 and 'Valid.' in checked.stdout, checked.stderr
        world.write_bytes(raw + b' ')
        with pytest.raises(ValueError, match='PRELOAD_WORLD_MISMATCH'):
            verify_preload_world(world, {'world_sdf': '', 'scene_tf_config': default_scene_tf_config_path()})


def test_empty_default_stages_no_models(tmp_path, monkeypatch):
    status, result = preflight(monkeypatch, tmp_path / 'run')
    assert status == 75 and 'preload_case' not in result and not (tmp_path / 'run/preload').exists()
    command = simulation.simulation_launch_command('/profile', '/runtime', '/deps', 'observer')
    assert command == ['ros2', 'launch', 'luggage_gazebo', 'sim_world.launch.py', 'profile_config:=/profile',
                       'operation_run_dir:=/runtime', 'semantic_pydeps_dir:=/deps', 'occupancy_backend:=observer']


def test_frozen_selector_requires_its_original_scene(tmp_path):
    spec = json.loads((CONFIG / 'preload_f1.json').read_bytes())
    selector = tmp_path / 'historical.json'
    selector.write_text(json.dumps(dict(schema='gazebo-preload-v1', layout='F1', first_task='floor',
                                        arrivals=['inch20', 'carryon'], c2_sha256=spec['c2_sha256'])))
    profile = tmp_path / 'historical.yaml'
    profile.write_text(PROFILE.read_text() + '\nscene_tf_config: ' + str(FROZEN_SCENE) + '\n')
    case = freeze_preload(selector, C2, profile, tmp_path / 'reset')
    assert case['scene_sha256'] == json.loads(C2.read_bytes())['scene']['sha256']
    verify_preload_world(case['world'], {'world_sdf': '', 'scene_tf_config': str(FROZEN_SCENE)})
    first = ET.parse(case['world']).findtext("./world/model[@name='g1_fixture_1']/pose")
    assert list(map(float, first.split()[:3])) == pytest.approx([-1.02, .82, .655], abs=1e-5)
    with pytest.raises(ValueError, match='PRELOAD_SCENE_MISMATCH'):
        freeze_preload(selector, C2, PROFILE, tmp_path / 'wrong_default')
    with pytest.raises(ValueError, match='PRELOAD_SCENE_MISMATCH'):
        freeze_preload(CONFIG / 'preload_f1.json', C2, profile, tmp_path / 'wrong_archive')


@pytest.mark.parametrize('damage', ['overlap', 'scene', 'rotation', 'hull'])
def test_invalid_physical_initial_state_refused(damage):
    data = json.loads(C2.read_bytes())
    if damage == 'overlap':
        a, b = data['fixtures']['F2']['old_boxes']
        b['center_container'] = a['center_container']
    elif damage == 'rotation':
        data['scene']['world_from_container']['quaternion_xyzw'][2] -= .001
    elif damage == 'hull':
        data['scene']['geometry_descriptor']['ceiling_z'] -= .001
    else:
        data['scene']['world_from_container']['translation'][0] += .001
    with pytest.raises(ValueError, match='PRELOAD_OVERLAP' if damage == 'overlap' else 'PRELOAD_SCENE'):
        initial_world(data, 'F2', load_scene_tf_config(FROZEN_SCENE))


@pytest.mark.parametrize('fault', ['observation', 'wrong_task', 'digest', 'scene', 'repinned', 'declared'])
def test_invalid_selector_and_truth_injection_precede_discovery(tmp_path, monkeypatch, fault):
    spec = json.loads((CONFIG / 'preload_f1.json').read_bytes())
    flags = []
    if fault == 'observation':
        spec['observation'] = {'old_boxes': json.loads(C2.read_bytes())['fixtures']['F1']['old_boxes']}
    elif fault == 'wrong_task':
        spec['first_task'] = 'stack'
    elif fault == 'digest':
        spec['c2_sha256'] = '0'*64
    elif fault in ('scene', 'repinned'):
        scene = tmp_path / 'scene.yaml'
        scene.write_bytes(Path(default_scene_tf_config_path()).read_bytes() + b'\n# changed\n')
        if fault == 'repinned':
            spec['scene_sha256'] = hashlib.sha256(scene.read_bytes()).hexdigest()
        profile = tmp_path / 'profile.yaml'
        profile.write_text(PROFILE.read_text() + '\nscene_tf_config: ' + str(scene) + '\n')
        flags = ['--profile-config', str(profile)]
    else:
        flags = ['--eval-declared-size']
    selector = tmp_path / 'case.json'
    selector.write_text(json.dumps(spec))
    status, result = preflight(monkeypatch, tmp_path / 'run', selector, flags=flags)
    assert status == 2 and result['outcome'] == 'PRELOAD_REFUSED' and result['nodes_started'] == 0
    assert 'preload_case' not in result and not (tmp_path / 'run/preload').exists()
    if fault in ('scene', 'repinned'):
        assert result['exception'] == 'ValueError:PRELOAD_SCENE_MISMATCH'


def test_driver_receives_only_the_requested_first_layer(tmp_path):
    case = freeze_preload(CONFIG/'preload_f2.json', C2, PROFILE, tmp_path/'setup')
    common = dict(start=True, box_count=2, map_initialization='observed-only',
                  entry_survey_config=CONFIG/'entry_survey_v2.json')
    normal = simulation.client_command('/runtime', '/driver', **common)
    ranked = simulation.client_command('/runtime', '/driver', **common, first_placement_task=case['first_task'])
    assert ranked[ranked.index('--first-placement-task') + 1] == 'stack'
    assert [arg for arg in ranked if arg not in ('--first-placement-task', 'stack')] == normal
    for start in (False, True):
        survey = simulation.client_command('/runtime', '/driver', **dict(common, start=start, box_count=1),
                                           entry_survey_only=start, first_placement_task='stack')
        assert '--first-placement-task' not in survey


@pytest.mark.parametrize('damage', ['manifest', 'binding', 'transform', 'selector', 'wrong_schema'])
def test_launch_refuses_incomplete_or_inconsistent_preload(tmp_path, damage):
    folder = tmp_path / 'reset'
    case = freeze_preload(CONFIG / 'preload_f2.json', C2, PROFILE, folder)
    if damage == 'manifest':
        (folder / 'manifest.json').rename(folder / 'missing.json')
    elif damage == 'selector':
        (folder / 'selector.json').rename(folder / 'missing.json')
    elif damage == 'wrong_schema':
        (folder / 'selector.json').write_bytes((CONFIG / 'stack14_a.json').read_bytes())
    else:
        path = folder / 'g1_scene.json'
        site = json.loads(path.read_bytes())
        if damage == 'binding':
            site['c2_sha256'] = '0' * 64
        else:
            site['world_from_container']['translation'][0] += .001
        path.write_text(json.dumps(site))
    with pytest.raises(ValueError, match='PRELOAD_'):
        verify_preload_world(case['world'], {'world_sdf': '', 'scene_tf_config': default_scene_tf_config_path()})
