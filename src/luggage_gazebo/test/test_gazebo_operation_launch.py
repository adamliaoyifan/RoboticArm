import pytest


@pytest.mark.parametrize('value',['ogre','ogre2','unknown','ogre --bad',''])
def test_server_render_engine_selection_is_explicit_and_bounded(value):
    from luggage_sim_runtime.operation_launch import server_render_engine
    if value in ('ogre','ogre2'):
        assert server_render_engine({'server_render_engine':value})==value
    else:
        with pytest.raises(ValueError,match='UNSUPPORTED_SIMULATION_RENDER_ENGINE'):
            server_render_engine({'server_render_engine':value})
    assert server_render_engine({})=='ogre2'


def _sim_world_context(backend=None):
    import importlib.util
    from pathlib import Path
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    import os
    from ament_index_python.packages import get_package_share_directory
    path=(Path(get_package_share_directory('luggage_gazebo'))/'launch/sim_world.launch.py'
        if os.environ.get('G_INGRESS_TEST_MODE')=='installed' else
        Path(__file__).resolve().parents[1]/'launch/sim_world.launch.py')
    spec=importlib.util.spec_from_file_location('operation_sim_world_test',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    context=LaunchContext()
    if backend is not None:
        context.launch_configurations['profile_config']=str(
            path.parent.parent/'config/joint_operation.profile.yaml')
        context.launch_configurations['occupancy_backend']=backend
    for action in module.generate_launch_description().entities:
        if isinstance(action,DeclareLaunchArgument):action.execute(context)
    return module, context


@pytest.mark.parametrize('backend',[None,'observer','grid_g'])
def test_every_default_can_actually_resolve_from_declared_launch_arguments(backend):
    module, context = _sim_world_context(backend)
    resolved=module._resolved_launch_config(context)
    assert set(resolved)==set(module._default_launch_values())
    assert resolved['pickup_mode'] == 'continuous'
    assert resolved['pickup_in_process'] == 'false'
    context.launch_configurations.update({'pickup_mode': 'event', 'pickup_in_process': 'true'})
    candidate = module._resolved_launch_config(context)
    assert candidate == {**resolved, 'pickup_mode': 'event', 'pickup_in_process': 'true'}
    assert resolved['planning_pipeline']=='joint_operation'
    assert resolved['occupancy_backend']==(backend or 'observer')
    if backend is None:
        from luggage_sim_runtime.operation_launch import operation_search_parameters
        from luggage_sim_runtime.operation_connection_launch import connection_selection
        assert operation_search_parameters(resolved)['search_mode'] == 'canonical'
        assert resolved['operation_settled_geometry_policy_file'] == 'builtin_1cm'
        assert resolved['operation_o_sources'] == 'lidar'
        assert resolved['operation_atlas_mode'] == 'disabled'
        assert resolved['atlas_enabled'] == 'false'
        assert resolved['operation_post_place_completion_policy'] == 'top_fresh'
        selection = connection_selection(resolved)
        assert selection.backend == 'eit_star' and selection.interface == 'v2'
        assert selection.random_seed == 1 and not selection.direct_check
        assert not selection.reuse_graph and selection.routing == 'ordered'
        assert resolved['trajectory_postprocess_backend'] == 'ompl_totg'
        assert resolved['observation_postprocess_backend'] == 'ompl_totg'
        assert int(resolved['operation_candidate_limit']) == 32
        assert int(resolved['operation_max_native_candidates']) == 64
        assert int(resolved['operation_max_branch_attempts']) == 32
        assert float(resolved['operation_prepare_budget_s']) == 1200.
        assert float(resolved['operation_execution_budget_s']) == 1200.
        assert int(resolved['operation_search_session_max_bytes']) == 1073741824


@pytest.mark.parametrize('in_process', ['false', 'true'])
@pytest.mark.parametrize('stage', ['semantic_segmenter', 'semantic_point_filter'])
def test_sim_world_pickup_overrides_reach_ros_nodes(tmp_path, monkeypatch, in_process, stage):
    from contextlib import ExitStack
    from pathlib import Path
    import tempfile
    from ament_index_python.packages import get_package_share_directory
    from launch.actions import ExecuteProcess
    from launch.utilities import perform_substitutions
    from launch_ros.actions import Node
    from rclpy.context import Context
    from rclpy.node import Node as RosNode

    launch, context = _sim_world_context()
    context.launch_configurations.update(
        operation_run_dir=str(tmp_path / 'run'), pickup_mode='event', pickup_in_process=in_process)
    monkeypatch.setattr(launch, '_check_renderer', lambda: None)
    monkeypatch.setattr(launch, '_require_semantic_assets', lambda *args: None)
    monkeypatch.setattr(launch, '_semantic_pydeps_env', lambda cfg: ('/deps', []))
    monkeypatch.setattr(launch, '_spawn_scene_and_robot', lambda *args, **kwargs: [])
    monkeypatch.setattr(ExecuteProcess, 'execute', lambda self, context: None)
    monkeypatch.setattr(tempfile, 'tempdir', str(tmp_path))
    executable = 'pickup_pipeline_node.py' if in_process == 'true' else stage + '_node.py'
    action, = (a for a in launch._launch_setup(context)
               if isinstance(a, Node) and a.node_executable == executable)
    action.execute(context)
    args = [perform_substitutions(context, arg) for arg in action.cmd[1:]]

    share = Path(get_package_share_directory('luggage_perception'))
    from luggage_description.scene_tf_config_utils import load_scene_tf_config, pickup_platform_top_in_world
    scene = load_scene_tf_config(launch._resolved_launch_config(context)['scene_tf_config'])
    platform, _ = pickup_platform_top_in_world(scene)
    expected = {
        'semantic_segmenter': dict(workspace_center_xy=list(platform[:2]), workspace_margin_m=.15,
                                   require_backend='bbox_fill', pickup_mode='event',
                                   model_name=str(share / 'models/yolov8s-world.pt')),
        'semantic_point_filter': dict(publish_untracked_cargo=True, untracked_include_obstacle=True),
    }[stage]
    # Let ROS resolve named and wildcard parameter files. A dict merge misses their precedence.
    with ExitStack() as cleanup:
        ros = Context()
        ros.init(args=[executable, *args])
        cleanup.callback(ros.try_shutdown)
        node = RosNode(stage, context=ros, automatically_declare_parameters_from_overrides=True)
        cleanup.callback(node.destroy_node)
        assert {k: node.get_parameter(k).value for k in expected} == expected


def test_observed_profile_matches_headless_resolution(tmp_path):
    from pathlib import Path
    from ament_index_python.packages import get_package_share_directory
    from luggage_description.operation_defaults import resolve_operation
    from luggage_description.runtime_profile import load_profile

    module, context = _sim_world_context(None)
    path = Path(__file__).resolve().parents[3] / 'scripts/production/config/observed_cpp_vertical.yaml'
    overrides = {'operation_run_dir': str(tmp_path)}
    context.launch_configurations.update(profile_config=str(path), **overrides)
    gazebo = module._resolved_launch_config(context)
    expected = resolve_operation(get_package_share_directory('luggage_description'),
                                 load_profile(path), overrides)
    assert gazebo.receipt() == expected.receipt()
    assert gazebo['operation_elevation_max_age_ms'] == '3600000'
    assert gazebo['operation_support_policy'] == 'continuous_plane_contact_v2'
    assert gazebo is module._resolved_launch_config(context)
