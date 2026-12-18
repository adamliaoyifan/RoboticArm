"""Offline tests for the PR11 map pipeline wiring and startup guards.

`open_map` is a context manager: every guard fires on __enter__, so the
tests enter it. The mask-transition contract belongs to the driver and
the C++ front-end; integration with the real nodes is PR11's live run.
"""
import pytest

from pathlib import Path
from luggage_newton.map_pipeline import open_map
from luggage_newton.operation import resolved_configuration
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
