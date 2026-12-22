"""Full-operation simulation composition; no client and no startup motion.

The caller supplies the exact already-expanded Gazebo model used by RSP and
move_group. This module selects one map and the plan-only native services.
"""
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from scipy.spatial.transform import Rotation
import yaml

from luggage_description.runtime_identity import scene_revision_from_path
from luggage_description.scene_tf_config_utils import load_scene_tf_config, world_transform
from luggage_description.container_geometry import descriptor_from_scene_config
from luggage_description.operation_defaults import operation_elevation_stats, operation_support
from luggage_mapping.configuration import owner_configuration
from luggage_packing.continuous_support import support_settings
from luggage_sim_runtime.operation_map_launch import selected_map_backend, selected_map_nodes
from luggage_planning.deploy import production_nodes
from luggage_planning.joint_operation.atlas_activation import require_atlas_disabled


def operation_search_parameters(config):
    """Validate mode/subset at launch, before creating a simulation run."""
    from luggage_planning.joint_operation.search_configuration import SearchConfiguration
    orientations=config.get('operation_search_allowed_orientations','wdh,dwh')
    if isinstance(orientations,str): orientations=tuple(value.strip() for value in orientations.split(','))
    selection=SearchConfiguration(str(config.get('operation_search_mode','legacy')),
        tuple(orientations),int(config.get('operation_search_session_max_bytes',1024*1024*1024)),
        pipeline_mode=str(config.get('operation_pipeline_mode', 'reference')),
        placement_policy=str(config.get('operation_placement_policy', 'legacy')))
    if config.get('operation_post_place_completion_policy', 'top_fresh') != 'top_fresh':
        raise ValueError('POST_PLACE_TOP_FRESH_REQUIRED')
    return dict(search_mode=selection.mode,pipeline_mode=selection.pipeline_mode,placement_policy=selection.placement_policy,
        search_allowed_orientations=[value.value for value in selection.allowed_orientation_ids],
        search_session_max_bytes=selection.session_max_bytes)



def operation_vertical_policy(config):
    """One versioned vertical policy per launch; refuses before any consumer starts."""
    from luggage_planning.joint_operation.vertical_policy import resolve_runtime_policy
    return resolve_runtime_policy(config)


def operation_path_cache_directory(config):
    """Select proposal storage once; run-local mode cannot inherit another run."""
    scope=str(config.get('operation_path_cache_scope','shared'))
    if scope=='shared':return str(Path.home()/'.ros'/'luggage_successful_paths')
    if scope=='disabled':return ''
    if scope!='run_local':raise ValueError('UNKNOWN_OPERATION_PATH_CACHE_SCOPE')
    folder=Path(config['operation_run_dir'])
    if not folder.is_absolute():raise ValueError('ABSOLUTE_RUN_LOCAL_PATH_CACHE_REQUIRED')
    return str(folder/'successful_paths')


def server_render_engine(config):
    """Explicit simulator sensor backend; never a map or collision-policy knob."""
    engine = str(config.get('server_render_engine', 'ogre2'))
    if engine not in ('ogre', 'ogre2'):
        raise ValueError('UNSUPPORTED_SIMULATION_RENDER_ENGINE')
    return engine


def operation_evidence_lifetime_s(config):
    """Retain the same acquisition for the composed, bounded operation window.

    This is storage lifetime, not physical freshness or timestamp renewal.
    Identity/model changes still revoke the owner's frozen evidence.
    """
    from luggage_planning.joint_operation.preparation_profile import execution_observation_age_limit_ns
    preparation = float(config['operation_prepare_budget_s'])
    execution = float(config.get('operation_execution_budget_s', 600.))
    if not math.isfinite(execution) or execution <= 0:
        raise ValueError('FINITE_OPERATION_EXECUTION_BUDGET_REQUIRED')
    return execution_observation_age_limit_ns(preparation) / 1e9 + execution


def operation_perception_parameters(config):
    if config.get('planning_pipeline') != 'joint_operation':
        return {}
    return {'frozen_suction_lifetime_s':operation_evidence_lifetime_s(config)}


def _payload_mask_padding_m(config):
    """Shell outside the carried safety envelope. This value is the whole shell."""
    padding = float(config.get('operation_payload_mask_padding_m', 0.040))
    if not math.isfinite(padding) or padding < 0.:
        raise ValueError('PAYLOAD_MASK_PADDING_REQUIRED')
    return padding


def simulated_self_mask_error_bound(robot_xml):
    """Half a configured simulator range bin, never a real-sensor calibration.

    The current GPU LiDAR declares a 1cm bin. Captured own-surface residuals
    below 1mm still evade exact containment. This bound only grows the
    lidar self-mask. It is not a collision margin.
    """
    bins = [float(item.text) for item in ET.fromstring(robot_xml).findall(
        './/sensor/lidar/range/resolution')]
    if any(not math.isfinite(value) or value <= 0. for value in bins):
        raise ValueError('INVALID_SIMULATED_RANGE_RESOLUTION')
    return max(bins,default=0.) / 2.


def check_operation_atlas(config):
    require_atlas_disabled(config.get('operation_atlas_mode', 'disabled'))
    if (str(config.get('atlas_enabled', 'false')).lower() != 'false'
            or str(config.get('atlas_runtime_config', '')).strip()
            or str(config.get('operation_atlas_prefer_branch_quality', 'false')).lower() != 'false'):
        raise ValueError('OPERATION_ATLAS_RETIRED')


def validate_operation_selection(config):
    from luggage_sim_runtime.operation_connection_launch import connection_selection
    connection_selection(config)
    pipeline = config['planning_pipeline']
    if pipeline != 'joint_operation':
        raise ValueError('LEGACY_SEGMENTED_ROUTING_RETIRED: planning_pipeline must be joint_operation')
    check_operation_atlas(config)
    selected_map_backend(config)
    operation_support(config)
    operation_search_parameters(config)
    operation_path_cache_directory(config)
    required = ('use_moveit', 'use_motion', 'use_vacuum', 'use_perception', 'use_semantic')
    enabled = lambda name: str(config[name]).lower() == 'true'
    if any(not enabled(name) for name in required):
        raise ValueError('joint_operation requires MoveIt, motion, vacuum and measured perception')
    if any(enabled(name) for name in ('use_cargo_map', 'use_packing', 'start_placement_prior', 'frame_runtime')):
        raise ValueError('joint_operation composes its own map/placement/native owners; disable legacy owners')
    if config['top_surface_mode'] != 'dynamic':
        raise ValueError('joint_operation requires measured dynamic suction support')
    folder = Path(config['operation_run_dir'])
    if not folder.is_absolute() or folder.exists():
        raise ValueError('operation_run_dir must be an absolute fresh evidence directory')
    return True


def operation_o_sources(config):
    """Existing launch knob selects measured inputs for either map backend."""
    selected=str(config.get('operation_o_sources','rgbd_lidar'))
    if selected not in ('rgbd','lidar','rgbd_lidar'):
        raise ValueError('UNSUPPORTED_OPERATION_O_SOURCES')
    return selected


def _simulation_structure(scene):
    """Only the registered simulation instance has a CAD-to-container binding."""
    from luggage_description.container_structure import ContainerStructure
    instance = load_scene_tf_config(scene).get('gazebo', {}).get('container_model')
    if instance != 'airport_container_real' or Path(scene).name != 'scene_tf_deploy_update.yaml':
        return None
    path = Path(get_package_share_directory('luggage_description'))/'config/airport_container_real.structure.json'
    raw = path.read_bytes()
    if hashlib.sha256(raw).hexdigest() != 'd1b169c23cd867f407d76e79e02f041fc3490308cbc2ef84c0a3698c1534ef1e':
        raise ValueError('STRUCTURE_ARTIFACT_CORRUPT')
    record = json.loads(raw)
    if record['container_instance_id'] != instance or record['source_kind'] != 'cad':
        raise ValueError('STRUCTURE_INSTANCE_MISMATCH')
    return ContainerStructure.from_record(record)


def operation_owner(config, folder, lidar_floor_range_error_m):
    backend = selected_map_backend(config)
    sources = operation_o_sources(config)
    scene = config['scene_tf_config']
    local_surface = str(config.get('operation_lidar_local_surface', 'false')).lower()
    if local_surface not in ('true', 'false') or (
            local_surface == 'true' and (backend != 'observer' or sources != 'lidar')):
        raise ValueError('LOCAL_SURFACE_REQUIRES_LIDAR_OBSERVER')
    ray_policy = config.get('operation_lidar_ray_policy', 'recorded')
    if ray_policy not in ('recorded', 'bounded_surface'):
        raise ValueError('INVALID_LIDAR_RAY_POLICY')
    if ray_policy == 'bounded_surface' and (backend != 'observer' or sources != 'lidar'):
        raise ValueError('BOUNDED_SURFACE_REQUIRES_LIDAR_OBSERVER')
    return owner_configuration(backend=backend, scene=scene,
        structure_model=_simulation_structure(scene) if backend == 'observer' else None,
        elevation_stats=operation_elevation_stats(config),
        lidar_floor_range_error_m=lidar_floor_range_error_m,
        lidar_local_surface=local_surface == 'true',
        lidar_ray_policy=None if ray_policy == 'recorded' else ray_policy,
        resolution_override=config['cargo_map_resolution_m'],
        observer_config=str(Path(get_package_share_directory('uld_occ_observer'))/'config/observer.yaml'),
        artifact_root=folder/'map_owner')


def operation_frontend(config, source, robot, semantic, lidar_deskew, self_mask_error):
    from luggage_mapping.composition import self_mask_node_kwargs
    return self_mask_node_kwargs(use_sim_time=True,
            lidar_input_topic=config.get('operation_lidar_topic','/livox/lidar'),
            lidar_frame=config.get('operation_lidar_frame','livox_frame'),
            require_settled=str(config.get('operation_lidar_require_settled','true')).lower()=='true',
            max_joint_velocity_rad_s=float(config.get('operation_lidar_max_joint_velocity_rad_s',1.5)),
            deskew_enabled=lidar_deskew, self_mask_padding_m=self_mask_error,
            payload_mask_padding_m=_payload_mask_padding_m(config),
            structure_calibration_file=config.get('operation_lidar_structure_calibration_file',''),
            structure_geometry_hash=descriptor_from_scene_config(source).geometry_hash,
            structure_sensor_mount_id=config.get('operation_lidar_structure_sensor_mount_id',''),
            robot_description=robot,
            robot_description_semantic=semantic)


def operation_composition(config, robot_xml, semantic_xml, *, lidar_deskew=False, lidar_floor_range_error_m=None):
    from luggage_planning.deploy.ranker_launch import launch_ranker, ranker_binding
    from luggage_planning.joint_operation.spatial_error_policy import phase_geometry_parameters
    # Fail closed on the policy before the evidence directory or any node exists.
    from luggage_description.operation_ratios import OperationRatios
    ratios = OperationRatios.from_config(config)
    elevation, policy, overrides = operation_support(config)
    thresholds = support_settings(policy, overrides).get('support_thresholds')
    check_operation_atlas(config)
    vertical_policy = operation_vertical_policy(config)
    policy_file = str(config.get('operation_vertical_policy_file') or '').strip()
    from luggage_planning.joint_operation.vertical_policy import policy_path
    policy_consumption = ({'vertical_policy_file': str(policy_path(policy_file)),
                           'vertical_policy_digest': vertical_policy.digest}
                          if vertical_policy is not None else {})
    binding = ranker_binding(launch_ranker(config))
    phase_parameters=phase_geometry_parameters(operation_search_parameters(config)['search_mode'],
        str(config.get('operation_settled_geometry_policy_file','')),
        str(config.get('operation_settled_geometry_calibration_file','')))
    from luggage_sim_runtime.operation_connection_launch import connection_selection
    connection_config=connection_selection(config)
    sources=operation_o_sources(config)
    backend=selected_map_backend(config)
    folder = Path(config['operation_run_dir'])
    folder.mkdir(parents=True, exist_ok=False)
    scene = config['scene_tf_config']
    source = load_scene_tf_config(scene)
    translation, rpy = world_transform(source, 'container_link')
    owner = operation_owner(config, folder, lidar_floor_range_error_m)
    revision = scene_revision_from_path(scene)
    self_mask_error = simulated_self_mask_error_bound(robot_xml)
    atlas_parameters = dict(atlas_mode='disabled')
    atlas_preflight = dict(mode='disabled', status='ATLAS_DISABLED', parameters={},
                           artifact_sha256='', qualified=False)
    (folder/'atlas_preflight.json').write_text(json.dumps(atlas_preflight,indent=2)+'\n')
    common = dict(use_sim_time=True, frame_scene_revision=revision,
        support_policy=policy,
        support_thresholds_json=ParameterValue(
            json.dumps(thresholds, sort_keys=True) if thresholds is not None else '', value_type=str),
        pipeline_mode=operation_search_parameters(config)['pipeline_mode'],
        **phase_parameters,
        successful_path_cache_directory=operation_path_cache_directory(config),
        robot_description=ParameterValue(robot_xml, value_type=str),
        robot_description_semantic=ParameterValue(semantic_xml, value_type=str),
        container_translation=list(translation),
        container_quaternion_xyzw=Rotation.from_euler('xyz', rpy).as_quat().tolist(),
        observer_geometry_file=owner.geometry_file, observer_config_file=owner.observer_config_file,
        map_backend=backend, map_static_environment=True, cargo_map_resolution_m=str(owner.resolution_m),
        # Occupied cells stay at their measured size. The safety envelope is
        # the collision body; do not grow OCC by a second hardcoded margin.
        scene_tf_config=scene,
        collision_margin_m=vertical_policy.collision.collision_margin_m if vertical_policy else 0.,
        vertical_collision_margin_m=vertical_policy.collision.vertical_collision_margin_m if vertical_policy else 0.)
    kinematics_path = Path(get_package_share_directory('elfin_moveit_config'))/'config/kinematics.yaml'
    kinematics = {'robot_description_kinematics': yaml.safe_load(kinematics_path.read_text())}
    owner_node, placement_map = selected_map_nodes(owner, scene=scene, revision=revision,
        sources=sources, lidar_frame=config.get('operation_lidar_frame','livox_frame'))
    # Cloud callbacks are serialized: a lidar-only map has no depth consumer,
    # so do not enqueue unused depth work ahead of LiDAR acquisitions.
    depth_adapter = [] if sources == 'lidar' else [
        Node(package='luggage_perception', executable='observer_depth_node.py', name='observer_depth',
            output='screen', parameters=[dict(use_sim_time=True,
                pixel_stride=int(config.get('operation_depth_pixel_stride',4)),
                max_rate_hz=float(config.get('operation_depth_max_rate_hz',0)))],
            remappings=[('/luggage/observation/optical_points',
                         '/luggage/observation/optical_points_unmasked')])]
    nodes = [Node(**owner_node), *depth_adapter,
        Node(**operation_frontend(config, source, common['robot_description'],
                                  common['robot_description_semantic'], lidar_deskew, self_mask_error)),
        Node(package='luggage_packing', executable='placement_planner_node.py', name='placement_planner',
            output='screen', parameters=[dict(use_sim_time=True, scene_tf_config=scene,
                atlas_enabled=False, atlas_runtime_config='',
                **placement_map,
                collision_margin_m=common['collision_margin_m'],
                vertical_collision_margin_m=common['vertical_collision_margin_m'])])]
    nodes.extend(Node(**spec) for spec in production_nodes.native_checks(
        common, kinematics, connection=connection_config.native_parameters))
    nodes.append(Node(**production_nodes.prepare(
        common, folder=folder, binding=binding, overlays=[atlas_parameters], options=dict(
            **({'attachment_geometry_config': config['attachment_geometry_config']}
               if config.get('attachment_geometry_config') else {}),
            min_support_ratio=ratios.min_support_ratio,
            operation_ratios_sha256=ratios.digest,
            eval_placement_inset_m=float(config.get('eval_placement_inset_m', 0.)),
            simulation_cpp_decision=str(config.get('operation_cpp_decision','false')).lower()=='true',
            trajectory_postprocess_backend=str(config.get('trajectory_postprocess_backend','off')),
            **operation_search_parameters(config),
            **connection_config.prepare_parameters,
            connection_guide_repair_enabled=str(config.get('operation_connection_guide_repair_enabled','true')).lower()=='true',
            connection_max_edge_s=float(config.get('operation_connection_max_edge_s',2.)),
            placement_batch_size=int(config.get('operation_placement_batch_size',4)),
            max_native_candidates=int(config.get('operation_max_native_candidates',16)),
            max_branch_attempts=int(config.get('operation_max_branch_attempts',3)),
            max_branch_attempts_per_candidate=int(config.get('operation_max_branch_attempts_per_candidate',2)),
            max_contact_proposals_per_direction=int(config.get('operation_max_contact_proposals_per_direction',2)),
            issued_plan_lifetime_s=operation_evidence_lifetime_s(config),
            max_preparation_budget_s=float(config['operation_prepare_budget_s']),
            **policy_consumption))))
    (folder/'robot.urdf').write_text(robot_xml)
    (folder/'robot.srdf').write_text(semantic_xml)
    manifest = dict(pipeline='joint_operation', resolved=dict(config),
        elevation_stats=elevation or {'enabled': False},
        support_policy=dict(policy=policy, thresholds=thresholds),
        scene_revision=revision, model_sha256=hashlib.sha256((robot_xml+semantic_xml).encode()).hexdigest(),
        map_owner=dict(backend=owner.backend, resolution_m=owner.resolution_m,
                       geometry_file=owner.geometry_file, config_file=owner.observer_config_file),
        package_shares={name:get_package_share_directory(name) for name in
                        ('luggage_sim_runtime','luggage_planning','luggage_perception','luggage_description')},
        startup_authorizes_motion=False)
    if binding:
        manifest['position_ranking'] = binding
    if hasattr(config, 'digest'):
        manifest['operation_config_sha256'] = config.digest
        manifest['setting_sources'] = dict(config.sources)
    manifest['operation_ratios_sha256'] = ratios.digest
    manifest['operation_atlas'] = dict(atlas_preflight,parameters=atlas_parameters)
    manifest['perception_policy'] = operation_perception_parameters(config)
    manifest['issued_plan_lifetime_s'] = operation_evidence_lifetime_s(config)
    manifest['observer_self_mask'] = dict(geometry='actual_urdf_collision_shapes',
        payload_geometry='confirmed_measured_conservative_attachment',
        payload_state='acknowledged_vacuum_barrier_acquisition_time_history',
        unresolved_payload='refuse_whole_cloud',
        scale=1.,padding_m=self_mask_error,padding_source='half_simulator_range_resolution',
        transform_time='cloud_acquisition',
        missing_transform='bounded_exact_acquisition_wait_then_refuse_whole_cloud',
        transform_wait_parameters='observer_self_mask ROS parameters',
        removed_endpoint='discard_whole_ray')
    if lidar_deskew:
        manifest['observer_self_mask']['deskew_enabled'] = True
    manifest['observer_inputs'] = dict(selected=sources, lidar_frontend='cpp_direct',
        lidar_direct_topic=config.get('operation_lidar_topic','/livox/lidar'),
        integrated_sensors=([sources] if sources!='rgbd_lidar' else ['rgbd','lidar']),
        static_environment=True,
        physical_lidar_present=True, lidar_filtered_topic='/luggage/observation/lidar_points')
    manifest['observer_depth'] = dict(pixel_stride=int(config.get('operation_depth_pixel_stride',4)),
        source='direct_measured_pixels_no_interpolation', adapter_started=int(sources != 'lidar'))
    manifest['collision_policy'] = {key:common[key] for key in
        ('collision_margin_m','vertical_collision_margin_m')}
    if vertical_policy is not None:
        manifest['vertical_policy'] = dict(source=policy_file or 'builtin_adaptive',
            digest=vertical_policy.digest, **vertical_policy.as_dict())
    (folder/'launch.json').write_text(json.dumps(manifest, indent=2)+'\n')
    runtime = dict(common, **production_nodes.execution_parameters(folder),
        min_support_ratio=ratios.min_support_ratio,
        operation_o_sources=sources,
        operation_lidar_frame=config.get('operation_lidar_frame','livox_frame'),
        max_preparation_budget_s=float(config['operation_prepare_budget_s']),
        operation_max_budget_s=float(config.get('operation_execution_budget_s',600.)),
        operation_source_refresh_attempts=int(config.get('operation_source_refresh_attempts',2)),
        operation_post_place_views=int(config.get('operation_post_place_views',0)),
        operation_post_place_completion_policy=str(config.get('operation_post_place_completion_policy','top_fresh')),
        observation_postprocess_backend=str(config.get('observation_postprocess_backend','off')),
        release_observation_min_ratio=ratios.post_place_min_coverage_ratio,
        **policy_consumption)
    return nodes, runtime
