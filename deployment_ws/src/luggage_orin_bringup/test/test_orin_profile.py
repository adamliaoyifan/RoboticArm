"""Check installed Orin settings at the detector and both read-only map clients."""
import argparse
import asyncio
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetLaunchConfiguration
from launch_ros.utilities import evaluate_parameters, normalize_parameters
import numpy as np
import pytest

from luggage_description.container_geometry import descriptor_from_scene_config
from luggage_description.hardware_operation import add_hardware_map_arguments, hardware_map_inputs
from luggage_description.scene_tf_config_utils import load_scene_tf_config
from luggage_mapping.observer import ObserverConfiguration
from test_map_ownership import installed_launch, launch_context


@pytest.mark.parametrize('with_map', [False, True])
@pytest.mark.parametrize('in_process', [False, True])
@pytest.mark.parametrize('custom', [False, True])
def test_orin_frozen_binding_lifetime(tmp_path, monkeypatch, with_map, in_process, custom):
    from launch_ros.actions import Node

    context = LaunchContext()
    context.launch_configurations.update(start_livox='false', start_d555='false',
                                          pickup_in_process=str(in_process).lower())
    if custom:
        profile = tmp_path / 'site.yaml'
        profile.write_text('operation_prepare_budget_s: 90\noperation_execution_budget_s: 300\n')
        context.launch_configurations.update(profile_config=str(profile), operation_execution_budget_s='240')
    monkeypatch.setenv('ROS_HOME', str(tmp_path))
    detectors = []

    def capture(node, **kwargs):
        if kwargs['executable'] in ('luggage_detector_node.py', 'pickup_pipeline_node.py'):
            detectors.extend(evaluate_parameters(context, normalize_parameters(kwargs['parameters'][-1:])))

    def visit(actions):
        for action in actions:
            if isinstance(action, Node):
                continue
            if action.condition and not action.condition.evaluate(context):
                continue
            if isinstance(action, IncludeLaunchDescription):
                *settings, child = action.execute(context)
                visit(settings)
                visit(child.entities)
            elif isinstance(action, (DeclareLaunchArgument, OpaqueFunction, SetLaunchConfiguration)):
                visit(action.execute(context) or [])

    monkeypatch.setattr(Node, '__init__', capture)
    entry = installed_launch('luggage_orin_bringup', 'orin_mapping') if with_map else (
        installed_launch('luggage_perception', 'orin_perception'))
    visit(entry.generate_launch_description().entities)
    [detector] = detectors
    assert detector['frozen_suction_lifetime_s'] == (390. if custom else 2460.)
    assert detector['cloud_max_age_sec'] == 8.


@pytest.mark.parametrize('spacing', [None, .01])
def test_viewers_accept_complete_owner_grid(tmp_path, monkeypatch, spacing):
    scripts = Path(__file__).resolve().parents[3] / 'scripts'
    for path in (scripts / 'orin_web_lite', scripts / 'perception_web'):
        monkeypatch.syspath_prepend(str(path))
    from previews import SurfaceReader
    from snapshot import read_map

    monkeypatch.setenv('ROS_HOME', str(tmp_path))
    orin = installed_launch('luggage_orin_bringup', 'orin_mapping')
    monkeypatch.setattr(orin, 'Node', dict)
    profile = tmp_path / 'site.yaml'
    if spacing:
        profile.write_text(f'cargo_map_resolution_m: {spacing}\n')
    context = launch_context(orin, profile_config=str(profile) if spacing else '')
    params = orin._map_nodes(context)[0]['parameters'][0]
    owner = ObserverConfiguration.load(params['geometry_file'], params['config_file'])
    nx, ny, nz = owner.dimensions_xyz
    assert nx * ny == (29353 if spacing else 7425)
    parser = argparse.ArgumentParser()
    add_hardware_map_arguments(parser)
    args = parser.parse_args(['--profile-config', str(profile)] if spacing else [])
    scene, resolution = hardware_map_inputs(args)
    geometry = descriptor_from_scene_config(load_scene_tf_config(scene))
    reader = SurfaceReader(Mock(), geometry, resolution)
    assert reader.resolution == resolution == owner.resolution_m
    assert reader.shape == (ny, nx)

    identity = SimpleNamespace(geometry_hash=owner.descriptor()['geometry_hash'], map_revision=1)
    lease = SimpleNamespace(identity=identity, handle='h', validity=SimpleNamespace(state='VALID', generation=1),
                            age_ns=0, stale=False)
    y, x = np.indices((ny, nx))
    surface = SimpleNamespace(identity=identity, validity=lease.validity, done=True, x=x.ravel(), y=y.ravel(),
                              has_occupied=np.zeros(nx*ny, bool), top_z=np.zeros(nx*ny))
    reader.call = AsyncMock(side_effect=[lease, surface, None])
    height, _, _ = asyncio.run(reader.grid())
    assert height.shape == (ny, nx)

    def call(service, name, **kwargs):
        if name == 'get_snapshot':
            return lease
        if name == 'read_surface':
            return surface
        if name == 'read_cells':
            assert kwargs['end'] == [nx, ny, nz]
            return SimpleNamespace(identity=identity, validity=lease.validity, done=True,
                                   states=np.zeros(nx*ny*nz, dtype='u1'))

    image, _, _ = read_map(call, geometry, resolution)
    assert image.shape == (ny, nx, 3)
