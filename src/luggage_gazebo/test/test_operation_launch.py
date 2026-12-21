import pytest
from luggage_sim_runtime.operation_launch import validate_operation_selection


def test_connection_profile_selects_one_native_and_prepare_configuration():
    from luggage_sim_runtime.operation_connection_launch import connection_selection
    selection=connection_selection(dict(operation_connection_backend='lazy_prm',
        operation_connection_interface='v3',operation_connection_random_seed='7',
        operation_connection_direct_check='false',operation_connection_reuse_graph='true',
        operation_connection_routing='aperture_mixture'))
    assert selection.native_parameters==dict(connection_backend='lazy_prm',
        connection_random_seed=7,connection_direct_check=False)
    assert selection.prepare_parameters['connection_reuse_graph'] is True
    assert selection.prepare_parameters['connection_routing']=='aperture_mixture'


@pytest.mark.parametrize('seed',[True,1.5,'1.5','-1','NaN'])
def test_connection_seed_cannot_be_silently_truncated_or_coerced(seed):
    from luggage_sim_runtime.operation_connection_launch import connection_selection
    with pytest.raises(ValueError):
        connection_selection(dict(operation_connection_random_seed=seed))


@pytest.mark.parametrize('preparation,execution',[(300.,600.),(100.,540.)])
def test_frozen_observation_storage_covers_composed_action_window(preparation,execution):
    from luggage_sim_runtime.operation_launch import operation_perception_parameters
    from luggage_planning.joint_operation.preparation_profile import execution_observation_age_limit_ns
    config=dict(planning_pipeline='joint_operation',operation_prepare_budget_s=preparation,
                operation_execution_budget_s=execution)
    assert operation_perception_parameters(config)=={'frozen_suction_lifetime_s':
        execution_observation_age_limit_ns(preparation)/1e9+execution}
    assert operation_perception_parameters({'planning_pipeline':'legacy_segments'})=={}
    with pytest.raises(ValueError):
        operation_perception_parameters(dict(config,operation_execution_budget_s=float('nan')))


@pytest.mark.parametrize('value',['ogre','ogre2','unknown','ogre --bad',''])
def test_server_render_engine_selection_is_explicit_and_bounded(value):
    from luggage_sim_runtime.operation_launch import server_render_engine
    if value in ('ogre','ogre2'):
        assert server_render_engine({'server_render_engine':value})==value
    else:
        with pytest.raises(ValueError,match='UNSUPPORTED_SIMULATION_RENDER_ENGINE'):
            server_render_engine({'server_render_engine':value})
    assert server_render_engine({})=='ogre2'


@pytest.mark.parametrize('resolution,expected', [('0.01',.005),('0.002',.001)])
def test_simulated_self_mask_uses_declared_range_quantization(resolution,expected):
    from luggage_sim_runtime.operation_launch import simulated_self_mask_error_bound
    xml='<robot><gazebo><sensor><lidar><range><resolution>'+resolution+'</resolution></range></lidar></sensor></gazebo></robot>'
    assert simulated_self_mask_error_bound(xml)==expected
    assert simulated_self_mask_error_bound('<robot/>')==0.


@pytest.mark.parametrize('resolution',['nan','inf','0','-0.1'])
def test_invalid_simulated_range_bound_refuses(resolution):
    from luggage_sim_runtime.operation_launch import simulated_self_mask_error_bound
    with pytest.raises(ValueError):
        simulated_self_mask_error_bound('<robot><sensor><lidar><range><resolution>'+resolution+
            '</resolution></range></lidar></sensor></robot>')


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


def config(tmp_path):
    return dict(planning_pipeline='joint_operation',operation_run_dir=str(tmp_path/'fresh'),
        operation_prepare_budget_s='300.0',
        use_moveit='true',use_motion='true',use_vacuum='true',use_perception='true',use_semantic='true',
        use_cargo_map='false',use_packing='false',start_placement_prior='false',frame_runtime='false',
        top_surface_mode='dynamic')


def test_new_selection_accepts_single_explicit_owner(tmp_path):
    assert validate_operation_selection(config(tmp_path)) is True


@pytest.mark.parametrize('key,value',[
    ('planning_pipeline','v4'),('use_cargo_map','true'),('use_packing','true'),
    ('start_placement_prior','true'),('frame_runtime','true'),('use_moveit','false'),
    ('use_semantic','false'),('use_vacuum','false'),('top_surface_mode','legacy'),
    ('operation_run_dir',''),('operation_run_dir','relative')])
def test_bad_or_mixed_selection_refuses_before_startup(tmp_path,key,value):
    settings=config(tmp_path);settings[key]=value
    with pytest.raises(ValueError):validate_operation_selection(settings)


def test_existing_evidence_never_overwritten(tmp_path):
    settings=config(tmp_path);settings['operation_run_dir']=str(tmp_path)
    with pytest.raises(ValueError):validate_operation_selection(settings)


def test_explicit_old_pipeline_refuses_before_creating_evidence(tmp_path):
    settings=config(tmp_path);settings.update(planning_pipeline='legacy_segments',use_cargo_map='true')
    with pytest.raises(ValueError, match='LEGACY_SEGMENTED_ROUTING_RETIRED'):
        validate_operation_selection(settings)
    assert not (tmp_path/'fresh').exists()


@pytest.mark.parametrize('sources',['rgbd','lidar','rgbd_lidar'])
def test_composition_binds_one_owner_and_identical_native_model(tmp_path,monkeypatch,sources):
    import hashlib
    import json
    from pathlib import Path
    from ament_index_python.packages import get_package_share_directory
    from launch import LaunchContext
    from launch_ros.utilities import evaluate_parameters, normalize_parameters
    from luggage_sim_runtime import operation_launch
    monkeypatch.setattr(operation_launch,'Node',lambda **kwargs:kwargs)
    settings=config(tmp_path)
    settings.update(scene_tf_config=str(Path(get_package_share_directory('luggage_description'))/
        'config/scene_tf_deploy_update.yaml'),cargo_map_resolution_m='',
        operation_connection_max_edge_s='5.0',operation_max_branch_attempts='8',
        operation_max_branch_attempts_per_candidate='2',operation_max_contact_proposals_per_direction='3')
    settings['operation_o_sources']=sources
    settings['operation_path_cache_scope']='run_local'
    settings['operation_source_refresh_attempts']='3'
    settings['operation_execution_budget_s']='540.0'
    xml,semantic='<robot name="test"><link name="world"/></robot>','<robot name="test"/>'
    nodes,runtime=operation_launch.operation_composition(settings,xml,semantic)
    assert [node['package'] for node in nodes].count('uld_occ_observer')==1
    assert all(node['executable']!='cargo_volume_mapper_node.py' for node in nodes)
    consumers=[node for node in nodes if node['package']=='luggage_planning']
    assert {node['executable'] for node in consumers}=={
        'grasp_local_check_node','snapshot_joint_path_node','joint_operation_prepare_node.py'}
    for node in consumers:
        evaluated=evaluate_parameters(LaunchContext(),normalize_parameters(node['parameters']))[0]
        assert evaluated['robot_description']==xml
        assert evaluated['robot_description_semantic']==semantic
        assert evaluated['observer_geometry_file']==runtime['observer_geometry_file']
        assert evaluated['observer_config_file']==runtime['observer_config_file']
    manifest=json.loads((Path(settings['operation_run_dir'])/'launch.json').read_text())
    assert manifest['model_sha256']==hashlib.sha256((xml+semantic).encode()).hexdigest()
    assert manifest['startup_authorizes_motion'] is False
    observer=next(node for node in nodes if node['package']=='uld_occ_observer')
    inputs=evaluate_parameters(LaunchContext(),normalize_parameters(observer['parameters']))[0]
    assert bool(inputs['cloud_topic']) == (sources != 'lidar')
    assert inputs['lidar_cloud_topic']==('/luggage/observation/lidar_points' if sources in ('lidar','rgbd_lidar') else '')
    assert manifest['observer_inputs']['selected']==sources
    assert not any(node['executable']=='observer_lidar_node.py' for node in nodes)
    assert inputs['ingress_queue_capacity'] == inputs['worker_queue_capacity'] == 8
    assert manifest['observer_inputs']['lidar_frontend'] == 'cpp_direct'
    depth=[node for node in nodes if node['executable']=='observer_depth_node.py']
    # A lidar-only map reads no depth rays; a running depth adapter would only
    # hold lidar clouds behind depth clouds in the single-threaded self-mask.
    assert len(depth)==manifest['observer_depth']['adapter_started']==(0 if sources=='lidar' else 1)
    assert manifest['observer_depth']['pixel_stride']==4
    if depth:
        depth_parameters=evaluate_parameters(LaunchContext(),normalize_parameters(depth[0]['parameters']))[0]
        assert depth_parameters['pixel_stride']==4
        assert depth_parameters['max_rate_hz']==0.0
    lidar=next(node for node in nodes if node['executable']=='observer_self_mask_node')
    lidar_parameters=evaluate_parameters(LaunchContext(),normalize_parameters(lidar['parameters']))[0]
    assert lidar_parameters['require_settled'] is True
    assert lidar_parameters['payload_mask_padding_m'] == .04
    assert runtime['enable_joint_operation'] is True
    assert runtime['collision_margin_m'] == 0.
    assert runtime['vertical_collision_margin_m'] == 0.
    planner=next(node for node in nodes if node['executable']=='placement_planner_node.py')
    planner_parameters=evaluate_parameters(LaunchContext(),normalize_parameters(planner['parameters']))[0]
    assert planner_parameters['collision_margin_m'] == 0.
    assert planner_parameters['vertical_collision_margin_m'] == 0.
    assert runtime['operation_source_refresh_attempts'] == 3
    assert runtime['operation_max_budget_s'] == 540.
    prepare=next(node for node in consumers if node['executable']=='joint_operation_prepare_node.py')
    prepare_parameters={key:value
        for block in evaluate_parameters(LaunchContext(),normalize_parameters(prepare['parameters']))
        for key,value in block.items()}
    assert prepare_parameters['max_contact_proposals_per_direction']==3
    assert prepare_parameters['successful_path_cache_directory']==runtime['successful_path_cache_directory']==str(tmp_path/'fresh'/'successful_paths')
    assert prepare_parameters['atlas_mode'] == 'disabled'
    prepare=next(node for node in consumers if node['executable']=='joint_operation_prepare_node.py')
    prepare_parameters={}
    for group in evaluate_parameters(LaunchContext(),normalize_parameters(prepare['parameters'])):
        prepare_parameters.update(group)
    assert prepare_parameters['issued_plan_lifetime_s']==operation_launch.operation_evidence_lifetime_s(settings)
    assert manifest['issued_plan_lifetime_s']==prepare_parameters['issued_plan_lifetime_s']
    assert prepare_parameters['connection_max_edge_s']==5.
    assert prepare_parameters['max_branch_attempts']==8
    assert prepare_parameters['max_branch_attempts_per_candidate']==2
    placement=next(node for node in nodes if node['package']=='luggage_packing')
    settings=evaluate_parameters(LaunchContext(),normalize_parameters(placement['parameters']))[0]
    assert settings['atlas_enabled'] is False
    assert settings['atlas_runtime_config']==''
    assert manifest['operation_atlas']['mode']=='disabled'
    assert manifest['operation_atlas']['status']=='ATLAS_DISABLED'


def test_depth_rate_and_lidar_settling_switch_reach_the_adapters(tmp_path,monkeypatch):
    from pathlib import Path
    from launch import LaunchContext
    from launch_ros.utilities import evaluate_parameters, normalize_parameters
    from ament_index_python.packages import get_package_share_directory
    from luggage_sim_runtime import operation_launch
    monkeypatch.setattr(operation_launch,'Node',lambda **kwargs:kwargs)
    settings=config(tmp_path)
    settings.update(scene_tf_config=str(Path(get_package_share_directory('luggage_description'))/
        'config/scene_tf_deploy_update.yaml'),cargo_map_resolution_m='',
        operation_connection_max_edge_s='5.0',operation_max_branch_attempts='8',
        operation_max_branch_attempts_per_candidate='2',operation_max_contact_proposals_per_direction='3',
        operation_depth_max_rate_hz='10.0',operation_lidar_require_settled='false')
    settings['operation_path_cache_scope']='run_local'
    settings['operation_source_refresh_attempts']='3'
    settings['operation_execution_budget_s']='540.0'
    nodes,_=operation_launch.operation_composition(settings,'<robot name="test"><link name="world"/></robot>','<robot name="test"/>')
    parameters={node['executable']:evaluate_parameters(LaunchContext(),normalize_parameters(node['parameters']))[0]
                for node in nodes if node['package']=='luggage_perception'}
    assert parameters['observer_depth_node.py']['max_rate_hz']==10.0
    assert parameters['observer_self_mask_node']['require_settled'] is False


@pytest.mark.parametrize('options', [
    {'operation_atlas_mode': 'optional'}, {'operation_atlas_mode': 'required'},
    {'operation_atlas_prefer_branch_quality': 'true'}, {'atlas_runtime_config': '/old.yaml'},
    {'atlas_enabled': True}])
def test_retired_atlas_refuses_before_composition(tmp_path, options):
    from luggage_sim_runtime.operation_launch import validate_operation_selection, operation_composition
    settings = dict(config(tmp_path), **options)
    with pytest.raises(ValueError, match='OPERATION_ATLAS_RETIRED'):
        validate_operation_selection(settings)
    with pytest.raises(ValueError, match='OPERATION_ATLAS_RETIRED'):
        operation_composition(settings, '', '')
    assert not (tmp_path/'fresh').exists()


@pytest.mark.parametrize('mode', ['legacy', 'canonical'])
def test_retired_side_gate_cannot_replace_top_fresh(mode):
    from luggage_sim_runtime.operation_launch import operation_search_parameters
    with pytest.raises(ValueError, match='POST_PLACE_TOP_FRESH_REQUIRED'):
        operation_search_parameters(dict(operation_search_mode=mode,
                                         operation_post_place_completion_policy='legacy_sides'))


def test_stale_201_gazebo_atlas_is_refused_against_2117_scene():
    import hashlib
    from pathlib import Path
    from ament_index_python.packages import get_package_share_directory
    from luggage_planning.atlas.runtime import load_atlas_runtime,resolve_atlas_files
    from luggage_planning.joint_operation.atlas import load_operation_atlas
    from luggage_description.scene_tf_config_utils import world_transform,load_scene_tf_config
    from luggage_planning.placement_prior.contracts import Transform
    from scipy.spatial.transform import Rotation
    npz,meta=resolve_atlas_files(load_atlas_runtime(
        str(Path(get_package_share_directory('luggage_planning'))/'config/atlas_runtime_gazebo_operation.yaml')))
    folder=Path(npz).parent
    xml=(folder/'robot_description.xml').read_text()
    srdf=(folder/'robot_description_semantic.xml').read_text()
    receipt=folder/'operation_atlas_qualification.json'
    scene=Path(get_package_share_directory('luggage_description'))/'config/scene_tf_deploy_update.yaml'
    xyz,rpy=world_transform(load_scene_tf_config(str(scene)),'container_link')
    # 2026-12-10 ceiling raised to 2.117 m and 2026-12-11 ruling disables
    # default atlas loading without resampling: stale 2.01 atlas must refuse.
    with pytest.raises(ValueError,match='atlas reviewed runtime identity mismatch'):
        load_operation_atlas(npz,meta,receipt,scene,robot_description=xml,
            model_sha256=hashlib.sha256((xml+srdf).encode()).hexdigest(),
            scene_revision=hashlib.md5(scene.read_bytes()).hexdigest(),
            world_from_container=Transform(tuple(xyz),tuple(Rotation.from_euler('xyz',rpy).as_quat())))


def test_unknown_o_input_selection_refuses_before_launch():
    from luggage_sim_runtime.operation_launch import operation_o_sources
    assert operation_o_sources({})=='rgbd_lidar'
    with pytest.raises(ValueError,match='UNSUPPORTED_OPERATION_O_SOURCES'):
        operation_o_sources({'operation_o_sources':'disabled'})


@pytest.mark.parametrize('mode',['legacy','shared','joint','batched'])
def test_search_mode_and_orientation_subset_reach_composition(mode):
    from luggage_sim_runtime.operation_launch import operation_search_parameters
    selected=operation_search_parameters(dict(operation_search_mode=mode,
        operation_search_allowed_orientations='dwh',operation_search_session_max_bytes='1048576'))
    assert selected==dict(search_mode=mode,search_allowed_orientations=['dwh'],search_session_max_bytes=1048576,
                          pipeline_mode='reference',placement_policy='legacy')
    assert operation_search_parameters({})['search_mode']=='legacy'
    with pytest.raises(ValueError,match='UNSUPPORTED_OPERATION_ORIENTATION'):
        operation_search_parameters(dict(operation_search_allowed_orientations='wdh,whd'))


def test_capacity_runs_have_separate_proposal_caches_and_legacy_default(tmp_path):
    from pathlib import Path
    from luggage_sim_runtime.operation_launch import operation_path_cache_directory
    a=operation_path_cache_directory(dict(operation_path_cache_scope='run_local',operation_run_dir=str(tmp_path/'a')))
    c=operation_path_cache_directory(dict(operation_path_cache_scope='run_local',operation_run_dir=str(tmp_path/'c')))
    assert a!=c and Path(a).parent==tmp_path/'a' and Path(c).parent==tmp_path/'c'
    assert operation_path_cache_directory({})==str(Path.home()/'.ros/luggage_successful_paths')
    assert operation_path_cache_directory({'operation_path_cache_scope':'disabled'})==''
    with pytest.raises(ValueError):operation_path_cache_directory({'operation_path_cache_scope':'unknown'})
    with pytest.raises(ValueError):operation_path_cache_directory(dict(operation_path_cache_scope='run_local',operation_run_dir='relative'))


@pytest.mark.parametrize('sources', ['rgbd', 'lidar', 'rgbd_lidar'])
def test_standalone_map_launch_resolves_shared_frontend(monkeypatch, sources):
    import importlib.util
    from pathlib import Path
    from launch import LaunchContext
    path=Path(__file__).resolve().parents[2]/'luggage_mapping/launch/map_observer.launch.py'
    spec=importlib.util.spec_from_file_location('standalone_map', path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'Node', lambda **kwargs: kwargs)
    context=LaunchContext()
    context.launch_configurations.update(module.DEFAULTS, sources=sources,
        observer_geometry_file='/geometry.yaml', observer_config_file='/observer.yaml',
        robot_description='<robot/>', robot_description_semantic='<robot/>')
    nodes=module._nodes(context)
    assert len(nodes)==(2 if sources=='lidar' else 3)
    owner=nodes[0]['parameters'][0]
    assert owner['ingress_queue_capacity']==owner['worker_queue_capacity']==8
    frontend=nodes[1]['parameters'][0]
    assert frontend['direct_lidar_admission'] and frontend['deskew_enabled']
    assert frontend['point_timestamp_unit']=='ns'


def test_pick_observe_resolves_four_nodes(monkeypatch):
    import importlib.util
    from launch.actions import DeclareLaunchArgument
    from pathlib import Path
    from launch import LaunchContext
    from launch_ros.utilities import evaluate_parameters, normalize_parameters
    path=Path(__file__).resolve().parents[2]/'luggage_perception/launch/pick_observe.launch.py'
    spec=importlib.util.spec_from_file_location('shared_pick_observe', path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    monkeypatch.setattr(module, 'Node', lambda **kwargs: kwargs)
    description=module.generate_launch_description()
    context=LaunchContext()
    for entity in description.entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.execute(context)
    from launch.actions import OpaqueFunction
    nodes=[]
    for item in description.entities:
        if isinstance(item, OpaqueFunction):
            nodes.extend(item.execute(context))
        elif isinstance(item,dict):
            nodes.append(item)
    assert [n['name'] for n in nodes]==[
        'sensor_preprocessor','semantic_segmenter','semantic_point_filter','luggage_detector']
    params=evaluate_parameters(context, normalize_parameters(nodes[-1]['parameters']))[0]
    assert params['cloud_max_age_sec']==8. and params['estimate_retry_count']==4
    assert params['use_sim_time'] is False and params['top_surface_mode']=='dynamic'


def _vertical_settings(tmp_path):
    from pathlib import Path
    from ament_index_python.packages import get_package_share_directory
    settings = config(tmp_path)
    settings.update(scene_tf_config=str(Path(get_package_share_directory('luggage_description'))/
        'config/scene_tf_deploy_update.yaml'), cargo_map_resolution_m='')
    return settings


def test_default_launch_keeps_the_policy_out_of_consumers(tmp_path, monkeypatch):
    import json
    from pathlib import Path
    from luggage_sim_runtime import operation_launch
    monkeypatch.setattr(operation_launch, 'Node', lambda **kwargs: kwargs)
    settings = _vertical_settings(tmp_path)
    xml, semantic = '<robot name="test"><link name="world"/></robot>', '<robot name="test"/>'
    nodes, runtime = operation_launch.operation_composition(settings, xml, semantic)
    manifest = json.loads((Path(settings['operation_run_dir'])/'launch.json').read_text())
    assert manifest['elevation_stats'] == {'enabled': False}
    assert manifest['support_policy'] == dict(policy='native_horizontal_contact_v1', thresholds=None)
    assert runtime['support_policy'] == 'native_horizontal_contact_v1'
    assert 'vertical_policy' not in manifest
    assert 'vertical_policy_file' not in runtime and 'vertical_policy_digest' not in runtime
    assert all('vertical_policy_file' not in block
               for node in nodes for block in node['parameters'])


@pytest.mark.parametrize('explicit', [True, False])
def test_adaptive_policy_reaches_runtime_and_prepare(tmp_path, monkeypatch, explicit):
    import json
    from pathlib import Path
    from luggage_sim_runtime import operation_launch
    from luggage_planning.joint_operation.vertical_policy import default_policy_path, load_policy
    monkeypatch.setattr(operation_launch, 'Node', lambda **kwargs: kwargs)
    settings = _vertical_settings(tmp_path)
    settings.update(operation_cpp_decision=True, operation_atlas_mode='disabled',
                    operation_search_mode='canonical', occupancy_backend='observer',
                    trajectory_postprocess_backend='off')
    policy_file = default_policy_path()
    if explicit:
        settings['operation_vertical_policy_file'] = str(policy_file)
    xml, semantic = '<robot name="test"><link name="world"/></robot>', '<robot name="test"/>'
    nodes, runtime = operation_launch.operation_composition(settings, xml, semantic)
    default = load_policy(policy_file)
    assert runtime['vertical_policy_file'] == str(policy_file.resolve())
    assert runtime['vertical_policy_digest'] == default.digest
    manifest = json.loads((Path(settings['operation_run_dir'])/'launch.json').read_text())
    assert manifest['vertical_policy'] == dict(source=str(policy_file) if explicit else 'builtin_adaptive',
                                               digest=default.digest, **default.as_dict())
    prepare = next(node for node in nodes if node['executable']=='joint_operation_prepare_node.py')
    prepared = {}
    for block in prepare['parameters']:
        prepared.update(block)
    assert prepared['vertical_policy_file'] == str(policy_file.resolve())
    assert prepared['vertical_policy_digest'] == default.digest


def test_two_different_policies_can_never_start(tmp_path, monkeypatch):
    import yaml
    from luggage_sim_runtime import operation_launch
    from luggage_planning.joint_operation.vertical_policy import load_policy
    documents = []
    for index, gaps in enumerate(([0.050, 0.010], [0.050, 0.020])):
        document = load_policy('builtin_adaptive').as_dict()
        document['vertical'].update(release_gap_candidates_m=gaps)
        path = tmp_path/f'policy_{index}.yaml'
        path.write_text(yaml.safe_dump(document))
        documents.append(path)
    assert load_policy(str(documents[0])).digest != load_policy(str(documents[1])).digest
    monkeypatch.setattr(operation_launch, 'Node', lambda **kwargs: kwargs)
    xml, semantic = '<robot name="test"><link name="world"/></robot>', '<robot name="test"/>'
    for index, path in enumerate(documents):
        settings = _vertical_settings(tmp_path)
        settings['operation_run_dir'] = str(tmp_path/f'fresh_{index}')
        settings['operation_vertical_policy_file'] = str(path)
        with pytest.raises(ValueError, match='VERTICAL_POLICY_REQUIRES_OBSERVED_CPP'):
            operation_launch.operation_composition(settings, xml, semantic)
        assert not (tmp_path/f'fresh_{index}').exists()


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


@pytest.mark.parametrize('change', [
    dict(occupancy_backend='grid_g'),
    dict(operation_elevation_stats_enabled='false'),
    dict(operation_cpp_decision='false'),
    dict(operation_support_policy='unknown'),
    dict(operation_support_policy='native_horizontal_contact_v1', operation_support_thresholds_json='{}'),
    dict(operation_elevation_stats_enabled='1'),
    dict(operation_elevation_step_reset_m='0'),
    dict(operation_elevation_consistency_band_m='nan'),
    dict(operation_elevation_history_scans='1.5'),
    dict(operation_elevation_max_age_ms=str(2**32)),
    *[dict(operation_support_thresholds_json=value) for value in (
        '{', 'null', '[]', '{"unknown":0}', '{"max_plane_rms_m":true}',
        '{"max_plane_rms_m":"1"}', '{"max_plane_rms_m":-1}', '{"max_plane_rms_m":NaN}',
        '{"max_plane_rms_m":1e999}', '{"max_plane_rms_m":false,"max_plane_rms_m":0}',
        '{"max_plane_tilt_rad":1.5707963267948966}')],
])
def test_invalid_support_refused_before_run_creation(tmp_path, change):
    from luggage_description.operation_defaults import resolve_operation
    from luggage_sim_runtime.operation_launch import operation_composition

    settings = dict(_vertical_settings(tmp_path), occupancy_backend='observer', operation_cpp_decision='true',
                    operation_atlas_mode='disabled', trajectory_postprocess_backend='off',
                    operation_search_mode='canonical',
                    operation_elevation_stats_enabled='true',
                    operation_support_policy='continuous_plane_contact_v2')
    settings.update(change)
    with pytest.raises(ValueError):
        resolve_operation('/share', settings, {})
    with pytest.raises(ValueError):
        validate_operation_selection(settings)
    with pytest.raises(ValueError):
        operation_composition(settings, '<robot/>', '<robot/>')
    assert not (tmp_path/'fresh').exists()


def test_all_continuous_threshold_fields_round_trip():
    from dataclasses import asdict
    import json
    from luggage_description.operation_defaults import operation_support, resolve_operation
    from luggage_packing.continuous_support import CONTINUOUS, SupportThresholds

    thresholds = asdict(SupportThresholds())
    profile = dict(operation_cpp_decision=True, operation_elevation_stats_enabled=True,
                   operation_support_policy=CONTINUOUS, operation_support_thresholds_json=json.dumps(thresholds))
    _, policy, fields = operation_support(resolve_operation('/share', profile, {}))
    assert policy == CONTINUOUS and fields == thresholds


@pytest.mark.parametrize('support,coverage', [(.6, .6), (.8, .6), (.6, .8), (.8, .8)])
def test_joint_ratio_consumers(tmp_path, monkeypatch, support, coverage):
    from dataclasses import asdict
    import json
    from pathlib import Path
    from launch import LaunchContext
    from launch_ros.utilities import evaluate_parameters, normalize_parameters
    from luggage_description.operation_ratios import replay_ratios
    from luggage_mapping.observer import ObserverConfiguration
    from luggage_packing.continuous_support import CONTINUOUS, support_settings
    from luggage_planning.deploy.production_nodes import simulation_motion_nodes
    from luggage_sim_runtime import operation_launch

    monkeypatch.setenv('ELFIN_SUPPORT_POLICY', 'invalid')
    monkeypatch.setenv('ELFIN_SUPPORT_THRESHOLDS', 'invalid')
    module, context = _sim_world_context(None)
    run = tmp_path / 'run'
    context.launch_configurations.update(
        profile_config=str(Path(__file__).resolve().parents[3] /
                           'scripts/production/config/observed_cpp_vertical.yaml'),
        operation_run_dir=str(run), min_support_ratio=str(support),
        post_place_min_coverage_ratio=str(coverage))
    overrides = {'max_plane_rms_m': .002} if support == .8 else {}
    if overrides:
        context.launch_configurations['operation_support_thresholds_json'] = json.dumps(overrides)
    settings = module._resolved_launch_config(context)
    monkeypatch.setattr(operation_launch, 'Node', lambda **kwargs: kwargs)
    nodes, runtime = operation_launch.operation_composition(
        settings, '<robot name="test"><link name="world"/></robot>', '<robot name="test"/>')
    prepare, = [node for node in nodes if node['name'] == 'joint_operation_prepare']
    _, motion = simulation_motion_nodes(settings, {}, runtime)
    def evaluated(node):
        groups = evaluate_parameters(LaunchContext(), normalize_parameters(node['parameters']))
        return {k: v for group in groups for k, v in group.items()}
    params, execute = evaluated(prepare), evaluated(motion)
    manifest = json.loads((run / 'launch.json').read_text())
    thresholds = support_settings(CONTINUOUS, overrides)['support_thresholds']
    assert manifest['support_policy'] == dict(policy=CONTINUOUS, thresholds=thresholds)
    assert manifest['elevation_stats'] == dict(enabled=True, history_scans=256, step_reset_m=.05,
                                             max_age_ms=3600000, consistency_band_m=.01)
    for node in (params, execute):
        assert node['min_support_ratio'] == support
        assert node['support_policy'] == CONTINUOUS
        assert json.loads(node['support_thresholds_json']) == thresholds
        assert node['observer_config_file'] == manifest['map_owner']['config_file']
        owner = ObserverConfiguration.load(node['observer_geometry_file'], node['observer_config_file'])
        assert asdict(owner.elevation_stats) == manifest['elevation_stats']
    assert execute['release_observation_min_ratio'] == coverage
    assert 'release_observation_min_ratio' not in params
    archived = replay_ratios(manifest)
    assert params['operation_ratios_sha256'] == archived.digest
    assert (archived.min_support_ratio, archived.post_place_min_coverage_ratio) == (support, coverage)
