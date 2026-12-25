"""Offline tests for the PR11 map pipeline wiring and startup guards.

`open_map` is a context manager: every guard fires on __enter__, so the
tests enter it. The mask-transition contract belongs to the driver and
the C++ front-end; integration with the real nodes is PR11's live run.
"""
from pathlib import Path
from unittest.mock import Mock

import pytest
import yaml

from luggage_newton.map_pipeline import open_map
from luggage_newton.operation import resolved_configuration, scene_robot, semantic_for
from luggage_sim_runtime.operation_launch import (
    operation_frontend, operation_owner, simulated_self_mask_error_bound as self_mask_padding_m)
from luggage_description.scene_tf_config_utils import load_scene_tf_config
from luggage_mapping.composition import observer_node_kwargs


@pytest.fixture
def config(tmp_path):
    return resolved_configuration(Path(__file__).resolve().parents[3] /
        'scripts/production/config/observed_cpp_vertical.yaml', tmp_path)


LIDAR_URDF = """<robot name="r"><link name="livox_frame">
<sensor name="mid360" type="lidar"><lidar>
<range><resolution>0.01</resolution></range>
</lidar></sensor></link></robot>"""


def test_self_mask_padding_is_half_range_bin():
    assert self_mask_padding_m(LIDAR_URDF) == pytest.approx(0.005)
    assert self_mask_padding_m('<robot name="r"/>') == 0.
    with pytest.raises(ValueError):
        self_mask_padding_m(LIDAR_URDF.replace('>0.01<', '>-0.5<'))


def test_frontend_wiring_matches_production_composition(config):
    parameters = operation_frontend(config, load_scene_tf_config(config['scene_tf_config']),
                                    '<urdf/>', '<srdf/>', True, 0.005)['parameters'][0]
    assert parameters['lidar_input_topic'] == '/livox/lidar'
    assert parameters['lidar_frame'] == 'livox_frame'
    assert parameters['direct_lidar_admission'] is True
    assert parameters['require_payload_mask_barrier'] is True
    assert parameters['require_settled'] is False
    assert parameters['deskew_enabled'] is True
    assert parameters['point_timestamp_unit'] == 'ns'
    assert parameters['payload_mask_padding_m'] == pytest.approx(0.040)
    assert parameters['self_mask_padding_m'] == pytest.approx(0.005)
    assert parameters['robot_description'] == '<urdf/>'


def test_owner_is_single_lidar_subscriber(config, tmp_path):
    owner = operation_owner(dict(config, cargo_map_resolution_m='0.025'), tmp_path, .005)
    assert owner.resolution_m == .025
    parameters = observer_node_kwargs(owner, use_sim_time=True,
        sources=config['operation_o_sources'])['parameters'][0]
    assert parameters['input_mode'] == 'subscription'
    assert parameters['lidar_cloud_topic'] == '/luggage/observation/lidar_points'
    assert parameters['cloud_topic'] == '' and parameters['optical_frame'] == ''
    assert parameters['lidar_frame'] == 'livox_frame'
    assert parameters['use_sim_time'] is True
    assert parameters['ingress_queue_capacity'] == 8
    assert parameters['worker_queue_capacity'] == 8


def test_open_map_rejects_invalid_arrival_before_touching_assets(tmp_path):
    with pytest.raises(ValueError):
        with open_map(tmp_path, tmp_path, {'model_name': '', 'generation': 1},
                      config={'scene_tf_config': tmp_path / 'scene.yaml'}):
            pass
    with pytest.raises(ValueError):
        with open_map(tmp_path, tmp_path, {'model_name': 'carryon_1', 'generation': 0},
                      config={'scene_tf_config': tmp_path / 'scene.yaml'}):
            pass


def test_open_map_requires_a_scene_config_path(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '88')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    arrival = {'model_name': 'carryon_1_1', 'generation': 1}
    with pytest.raises(TypeError):
        open_map(tmp_path, tmp_path, arrival)
    with pytest.raises(ValueError, match='scene_tf_config unavailable'):
        with open_map(tmp_path, tmp_path, arrival,
                      config={'scene_tf_config': tmp_path / 'absent.yaml'}):
            pass


def test_open_map_runs_only_in_the_isolated_domain(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '7')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    with pytest.raises(RuntimeError, match='isolated simulation only'):
        with open_map(tmp_path, tmp_path,
                      {'model_name': 'carryon_1_1', 'generation': 1},
                      config={'scene_tf_config': tmp_path / 'scene.yaml'}):
            pass


def test_floor_range_error_uses_only_the_newton_sensor():
    from luggage_sim_runtime.newton_operation_launch import floor_range_error_m
    xml = LIDAR_URDF.replace('name="mid360"', 'name="mid360s"')
    other = '<sensor name="other"><lidar><range><resolution>0.1</resolution></range></lidar></sensor>'
    assert floor_range_error_m(xml.replace('</link>', other+'</link>')) == pytest.approx(.005)
    with pytest.raises(ValueError, match='MID360'):
        floor_range_error_m(LIDAR_URDF)


SCENE = """<robot name="S20"><link name="world"/><link name="livox_frame"/>
<joint name="mount" type="fixed"><parent link="world"/><child link="livox_frame"/>
<origin xyz="0 0 1"/></joint>
<ros2_control name="arm"/><gazebo reference="livox_frame">
<sensor name="mid360s"><lidar><range><resolution>0.01</resolution></range></lidar></sensor>
</gazebo></robot>"""


@pytest.fixture
def scene_root(tmp_path):
    (tmp_path/'fk').mkdir()
    (tmp_path/'fk/scene.urdf').write_text(SCENE)
    (tmp_path/'fk/scene.srdf').write_text('<robot name="S20"/>')
    return tmp_path


@pytest.mark.parametrize('value', ['', 'nan', 'inf', '0', '-1', 'invalid', '5e-324'])
def test_live_scene_requires_positive_finite_range_bin(scene_root, value):
    (scene_root/'fk/scene.urdf').write_text(SCENE.replace('0.01', value))
    with pytest.raises(ValueError, match='RANGE_RESOLUTION'):
        scene_robot(scene_root)


@pytest.mark.parametrize('xml', [
    SCENE.replace('mid360s', 'other'),
    SCENE.replace('</gazebo>', '<sensor name="mid360s"/></gazebo>'),
    SCENE.replace('<resolution>0.01</resolution>', ''),
    SCENE.replace('</range>', '<resolution>0.01</resolution></range>'),
], ids=['wrong-sensor', 'two-sensors', 'missing-bin', 'two-bins'])
def test_live_scene_requires_exactly_one_mid360s_range_bin(scene_root, xml):
    (scene_root/'fk/scene.urdf').write_text(xml)
    with pytest.raises(ValueError, match='MID360'):
        scene_robot(scene_root)


def test_operation_retains_calibration_outside_robot_description(scene_root, config, monkeypatch):
    import hashlib
    import json
    import xml.etree.ElementTree as ET
    from launch import LaunchContext
    from launch_ros.utilities import evaluate_parameters, normalize_parameters
    from luggage_sim_runtime import newton_operation_launch, operation_launch

    other = '<sensor name="other"><lidar><range><resolution>0.04</resolution></range></lidar></sensor>'
    original = SCENE.replace('</gazebo>', other+'</gazebo>')
    (scene_root/'fk/scene.urdf').write_text(original)
    monkeypatch.setattr(operation_launch, 'Node', lambda **kw: kw)
    monkeypatch.setattr(newton_operation_launch, 'Node', lambda **kw: kw)
    robot = scene_robot(scene_root)
    semantic = semantic_for(robot.urdf)
    output = scene_root/'operation'
    nodes, _ = newton_operation_launch.newton_operation_composition(
        dict(config, operation_run_dir=str(output)), robot, semantic)
    mask, = [n for n in nodes if n['executable'] == 'observer_self_mask_node']
    params = evaluate_parameters(LaunchContext(), normalize_parameters(mask['parameters']))[0]
    assert params['self_mask_padding_m'] == .02
    assert params['robot_description'] == (output/'robot.urdf').read_text() == robot.urdf
    assert [c.tag for c in ET.fromstring(robot.urdf)] == ['link', 'link', 'joint']
    launch = json.loads((output/'launch.json').read_bytes())
    assert launch['model_sha256'] == hashlib.sha256((robot.urdf+semantic).encode()).hexdigest()
    assert launch['observer_self_mask']['padding_m'] == .02
    assert yaml.safe_load(Path(launch['map_owner']['config_file']).read_bytes())['lidar_floor_range_error_m'] == .005
    assert (scene_root/'fk/scene.urdf').read_text() == original


@pytest.mark.parametrize('calibrated', [True, False])
def test_lidar_only_map_requires_pinned_calibration(scene_root, config, monkeypatch, calibrated):
    from luggage_newton import map_pipeline
    from research.newton_scene import motion_replay

    monkeypatch.setenv('ROS_DOMAIN_ID', '88')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setattr(motion_replay, 'model_inputs', lambda assets: (assets, {}))
    start = Mock(side_effect=RuntimeError('offline'))
    monkeypatch.setattr(map_pipeline.subprocess, 'Popen', start)
    arrival = dict(model_name='carryon_1_1', generation=1)
    if not calibrated:
        (scene_root/'fk/scene.urdf').write_text('<robot name="S20"/>')
        with pytest.raises(ValueError, match='MID360'):
            with open_map(scene_root, scene_root, arrival, config):
                pytest.fail()
        start.assert_not_called()
        return

    with pytest.raises(RuntimeError, match='offline'):
        with open_map(scene_root, scene_root, arrival, config):
            pytest.fail()
    mask = yaml.safe_load((scene_root/'observer_self_mask.yaml').read_bytes())['/**']['ros__parameters']
    assert mask['self_mask_padding_m'] == .005
    assert mask['robot_description'] == scene_robot(scene_root).urdf
    assert mask['robot_description_semantic'] == (scene_root/'fk/scene.srdf').read_text()
    owner = yaml.safe_load((scene_root/'uld_occ_observer.yaml').read_bytes())['/**']['ros__parameters']
    assert yaml.safe_load(Path(owner['config_file']).read_bytes())['lidar_floor_range_error_m'] == .005
