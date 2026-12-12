"""Expand the packing and pickup entries without executing nodes or device drivers."""
import json
from pathlib import Path
from unittest.mock import patch

import pytest
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetLaunchConfiguration,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters, normalize_parameters

from luggage_planning.deploy import deploy_profile


def expand(entry='packing', **settings):
    context = LaunchContext()
    context.launch_configurations.update(settings)
    path = Path(get_package_share_directory('luggage_planning')) / 'launch' / f'hardware_{entry}.launch.py'
    nodes = {}
    executor = []
    original = Node.__init__

    def capture(node, **kwargs):
        original(node, **kwargs)
        if node.condition is None or node.condition.evaluate(context):
            name = kwargs.get('name', kwargs['executable'])
            assert name not in nodes, f'duplicate launch owner: {name}'
            nodes[name] = kwargs['parameters']

    def visit(description):
        for action in description.entities:
            if isinstance(action, DeclareLaunchArgument):
                action.execute(context)
            elif isinstance(action, OpaqueFunction):
                for result in action.execute(context) or ():
                    if isinstance(result, SetLaunchConfiguration):
                        result.execute(context)
            elif isinstance(action, IncludeLaunchDescription):
                enabled = action.condition is None or action.condition.evaluate(context)
                arguments = dict(action.launch_arguments)
                if 'planning_pipeline' in arguments:
                    # The wrapper must forward this explicitly even with a shared context.
                    assert 'plan_only' in arguments
                if 'execution_backend' in arguments:
                    executor.append(enabled)
                if enabled and ('planning_pipeline' in arguments or 'preprocessor_config' in arguments):
                    *overrides, child = action.execute(context)
                    for override in overrides:
                        override.execute(context)
                    visit(child)

    # Asset admission requires a calibrated cell. Exercise the graph after admission.
    def admit(scene, atlas, **kwargs):
        return dict(scene_tf_path=scene, atlas_runtime_config=atlas)

    with patch.object(deploy_profile, 'resolve_deploy_profile', admit), patch.object(Node, '__init__', capture):
        visit(PythonLaunchDescriptionSource(str(path)).get_launch_description(context))
    [enabled] = executor
    # Evaluate the actual parameter maps without invoking the separate MoveIt xacro command.
    for name in ('luggage_detector', 'pickup_pipeline_node.py', 'move_group', 'vacuum_controller'):
        if name in nodes:
            [nodes[name]] = evaluate_parameters(context, normalize_parameters([nodes[name][-1]]))
    return enabled, nodes


@pytest.mark.parametrize('owner', ['local', 'external'])
@pytest.mark.parametrize('mode', ['continuous', 'event'])
@pytest.mark.parametrize('plan_only', [False, True])
@pytest.mark.parametrize('in_process', [False, True])
def test_packing_graph(tmp_path, owner, mode, plan_only, in_process):
    run = tmp_path / 'operation'
    options = {'plan_only': 'true'} if plan_only else {}
    executor, nodes = expand(operation_run_dir=str(run), map_owner=owner, pickup_mode=mode,
                             pickup_in_process=str(in_process).lower(), pickup_evidence_dir='auto',
                             **options)
    assert executor is (not plan_only)
    assert nodes['move_group']['allow_trajectory_execution'] is (not plan_only)
    assert nodes['vacuum_controller']['backend'] == ('stub' if plan_only else 'hardware')
    assert 'joint_operation_prepare' in nodes
    assert ('uld_occ_observer' in nodes) == (owner == 'local')
    assert 'cargo_volume_mapper' not in nodes
    receipt = json.loads((run / 'launch.json').read_text())
    assert receipt['map_owner']['location'] == owner
    assert receipt['startup_authorizes_motion'] is False
    detector = 'pickup_pipeline_node.py' if in_process else 'luggage_detector'
    assert {'pickup_pipeline_node.py', 'luggage_detector'} & nodes.keys() == {detector}
    parameters = nodes[detector]
    assert parameters['pickup_mode'] == mode
    assert parameters['pickup_evidence_dir'] == ('auto' if mode == 'event' and in_process else '')
    assert parameters['top_surface_mode'] == 'dynamic'
    assert parameters['depth_topic'] == '/luggage/preprocessed/camera/depth/image'
    assert parameters['publish_suction_top_domain'] is True


@pytest.mark.parametrize('override', [False, True])
def test_hardware_profile_and_cli_precedence(tmp_path, override):
    profile = tmp_path / 'hardware.yaml'
    profile.write_text('plan_only: true\nmap_owner: external\n')
    options = {'plan_only': 'false', 'map_owner': 'local'} if override else {}
    executor, nodes = expand(operation_run_dir=str(tmp_path / 'operation'), profile_config=str(profile),
                             operation_search_mode='canonical', start_perception='false', **options)
    assert not {'luggage_detector', 'pickup_pipeline_node.py'} & nodes.keys()
    assert executor is override
    assert ('uld_occ_observer' in nodes) == override
    assert nodes['move_group']['allow_trajectory_execution'] is override
    assert nodes['vacuum_controller']['backend'] == ('hardware' if override else 'stub')


@pytest.mark.parametrize('settings, reason', [
    ({'plan_only': 'typo'}, 'plan_only'),
    ({'start_planning': 'false'}, 'single planning'),
    ({'start_placement': 'true'}, 'owns O'),
    ({'map_owner': 'external', 'observer_input_mode': 'subscription'}, 'External O'),
    ({'map_owner': 'external', 'occupancy_backend': 'grid_g'}, 'External O'),
])
def test_conflicts_rejected_before_composition(tmp_path, settings, reason):
    run = tmp_path / 'operation'
    with pytest.raises(ValueError, match=reason):
        expand(operation_run_dir=str(run), **settings)
    assert not run.exists()


def test_independent_pick_keeps_domain_export_disabled():
    _, nodes = expand('pick', frame_runtime='false', start_planning='false')
    assert nodes['luggage_detector']['publish_suction_top_domain'] is False
    assert 'joint_operation_prepare' not in nodes
