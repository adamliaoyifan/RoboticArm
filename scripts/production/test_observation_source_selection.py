"""Actual production-runner arguments and capture selection, no Gazebo."""
import importlib.util
from pathlib import Path
import sys

import pytest


def runner():
    path=Path(__file__).with_name('simulation.py')
    spec=importlib.util.spec_from_file_location('_sensor_selection_runner',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    return module


@pytest.mark.parametrize('backend',['observer','grid_g'])
@pytest.mark.parametrize('selection',[None,'rgbd','lidar','rgbd_lidar'])
def test_actual_launch_preserves_profile_or_forwards_exact_override(backend,selection):
    command=runner().simulation_launch_command('/profile','/run','/deps',backend,selection)
    assert command[:4]==['ros2','launch','luggage_gazebo','sim_world.launch.py']
    assert 'occupancy_backend:='+backend in command
    sources=[arg for arg in command if arg.startswith('operation_o_sources:=')]
    assert sources==([] if selection is None else ['operation_o_sources:='+selection])
    assert all('--start' not in arg for arg in command)


@pytest.mark.parametrize('selection',['unknown','disabled','',False])
def test_invalid_source_choice_refuses_before_launch(selection):
    with pytest.raises(ValueError,match='observation_sources'):
        runner().simulation_launch_command('/profile','/run','/deps','observer',selection)
    with pytest.raises(ValueError,match='observation_sources'):
        runner().sensor_capture_topics(observation_sources=selection)


@pytest.mark.parametrize('selection',['rgbd','lidar','rgbd_lidar'])
@pytest.mark.parametrize('detector',[False,True])
def test_capture_keeps_common_topics_and_actual_mixed_pipeline(selection,detector):
    module=runner()
    common=set(module.sensor_capture_topics())
    topics=module.sensor_capture_topics(detector_inputs=detector,observation_sources=selection)
    assert common<=set(topics) and len(topics)==len(set(topics))
    lidar={'/livox/lidar','/luggage/observation/lidar_points_unmasked',
           '/luggage/observation/lidar_points','/luggage/observation/optical_points'}
    assert (lidar<=set(topics))==(selection in ('lidar','rgbd_lidar'))
    assert ('/luggage/semantic/instance_mask' in topics)==detector
    assert '/cargo_map/physical_input_status' in topics
    assert '/uld_occ_observer/receipts' in topics
    assert '/luggage/observation/self_mask_status' in topics
    assert ('/luggage/observation/lidar_status' in topics)==(selection in ('lidar','rgbd_lidar'))


def test_cli_invalid_selection_never_creates_run_directory(tmp_path,monkeypatch):
    output=tmp_path/'not_created'
    monkeypatch.setattr(sys,'argv',['simulation.py','--evidence',str(output),
        '--semantic-deps','/deps','--build-receipt','/build','--observation-sources','unknown'])
    with pytest.raises(SystemExit) as stopped:runner().main()
    assert stopped.value.code==2 and not output.exists()
