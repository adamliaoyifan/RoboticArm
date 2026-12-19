"""Explicit O real-cell packing composition; default occupancy input is LiDAR.

The physical executor, MoveIt, TF and measured perception are supplied by the
existing hardware bringup. This module replaces its independent pick planners
with the complete-operation owner. Initialization remains an explicit measured
or operator event, never an invented empty map at launch.
"""
import json
import os
from pathlib import Path

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from scipy.spatial.transform import Rotation

from luggage_description.scene_tf_config_utils import load_scene_tf_config, world_transform
from luggage_description.pickup_profile import resolve_pickup_profile, pickup_parameters
from luggage_description.runtime_identity import scene_revision_from_path
from luggage_mapping.configuration import owner_configuration
from luggage_mapping.composition import map_observer_nodes
from luggage_planning.deploy.ranker_launch import launch_ranker, ranker_binding


def validate_preview(pickup, vacuum_backend, external_map, map_sources, preview_profile_sha256, run_dir):
    if pickup.scene in ("g4", "g10") and vacuum_backend != "stub":
        raise ValueError("PREVIEW_REQUIRES_PLAN_ONLY")
    if preview_profile_sha256:
        import re
        if (vacuum_backend != 'stub' or not external_map or map_sources != 'lidar'
                or not re.fullmatch('[0-9a-f]{64}', preview_profile_sha256)):
            raise ValueError('G10_REQUIRES_PLAN_ONLY_EXTERNAL_LIDAR')
    study = bool(run_dir) and os.getenv('G10_STUDY_RUN') == str(Path(run_dir))
    if study and (not preview_profile_sha256 or pickup.scene != 'g10' or vacuum_backend != 'stub'):
        raise ValueError('G10_STUDY_PROFILE_REQUIRED')
    return study


def packing_nodes(*, scene, robot_xml, semantic_xml, kinematics, run_dir,
                  observer_config, vacuum_backend, collision_margin_m, vertical_collision_margin_m,
                  search_mode='legacy',pipeline_mode='reference',placement_policy='legacy',settled_geometry_policy_file='',settled_geometry_calibration_file='',
                  search_allowed_orientations='wdh,dwh',
                  map_sources='lidar', lidar_topic='/livox/lidar', lidar_frame='livox_frame',
                  require_settled=False, deskew_enabled=True, self_mask_padding_m=None,
                  pickup=None, external_map=False, preview_profile_sha256='', resolution_override='', position_ranker='native', policy_weights=''):
    if pickup is None:
        pickup = resolve_pickup_profile()
    study = validate_preview(pickup, vacuum_backend, external_map, map_sources,
                             preview_profile_sha256, run_dir)
    if map_sources not in ('rgbd', 'lidar', 'rgbd_lidar'):
        raise ValueError('UNSUPPORTED_MAP_SOURCES')
    if self_mask_padding_m is None:
        self_mask_padding_m = 0.02 if map_sources != 'rgbd' else 0.0
    from luggage_planning.joint_operation.pipeline_configuration import PipelineConfiguration
    PipelineConfiguration(pipeline_mode)
    from luggage_planning.joint_operation.search_configuration import SearchConfiguration
    from luggage_planning.joint_operation.orientations import check_orientation_backend
    search = SearchConfiguration(mode=search_mode, placement_policy=placement_policy,
        allowed_orientation_ids=tuple(v.strip() for v in search_allowed_orientations.split(',')))
    check_orientation_backend(search.allowed_orientation_ids, native_ranker=position_ranker == 'native')
    orientations = [v.value for v in search.allowed_orientation_ids]
    binding = ranker_binding(launch_ranker(dict(scene_tf_config=scene, operation_search_mode=search_mode,
        operation_position_ranker=position_ranker, operation_policy_weights=policy_weights)))
    from luggage_planning.joint_operation.spatial_error_policy import phase_geometry_parameters
    phase_parameters=phase_geometry_parameters(search_mode,settled_geometry_policy_file,settled_geometry_calibration_file)
    folder = Path(run_dir)
    if not folder.is_absolute() or folder.exists():
        raise ValueError('HARDWARE_PACKING_REQUIRES_FRESH_ABSOLUTE_RUN_DIRECTORY')
    if vacuum_backend not in ('hardware','stub'):
        raise ValueError('EXPLICIT_HARDWARE_OR_PLAN_ONLY_VACUUM_REQUIRED')
    from luggage_planning.joint_operation.certification import EndpointModel
    model = EndpointModel(robot_xml,semantic_xml,position_tolerance_m=.002,orientation_tolerance_rad=.02)
    config = load_scene_tf_config(scene)
    xyz,rpy = world_transform(config,'container_link')
    revision = scene_revision_from_path(scene)
    folder.mkdir(parents=True)
    owner = owner_configuration(backend='observer',scene=scene,observer_config=observer_config,
        artifact_root=folder/'map_owner', resolution_override=resolution_override)
    common = dict(use_sim_time=False,frame_runtime=False,frame_scene_revision=revision,
        search_mode=search_mode,pipeline_mode=pipeline_mode,placement_policy=placement_policy,**phase_parameters,
        robot_description=robot_xml,robot_description_semantic=semantic_xml,scene_tf_config=scene,
        container_translation=list(xyz),container_quaternion_xyzw=Rotation.from_euler('xyz',rpy).as_quat().tolist(),
        map_backend='observer',map_static_environment=True,
        observer_geometry_file=owner.geometry_file,observer_config_file=owner.observer_config_file,
        collision_margin_m=collision_margin_m,vertical_collision_margin_m=vertical_collision_margin_m,
        atlas_enabled=False,atlas_mode='disabled',
        enable_legacy_interfaces=False)
    receipt = dict(pickup_profile=pickup.as_dict(),pipeline='joint_operation',entry='hardware_packing',scene_revision=revision,
        search_allowed_orientations=orientations,
        phase_geometry=phase_parameters,search_mode=search_mode,pipeline_mode=pipeline_mode,placement_policy=placement_policy,
        model_sha256=model.model_sha256,scene_config=str(Path(scene).resolve()),
        map_owner=dict(backend='observer',resolution_m=owner.resolution_m,
            location='external' if external_map else 'local',
            geometry_file=owner.geometry_file,config_file=owner.observer_config_file),
        input_sources=map_sources.split('_'),
        observer_inputs=dict(selected=map_sources, lidar_frontend='cpp_direct', lidar_direct_topic=lidar_topic),motion_owners=['motion_planner'],
        production_services=['/joint_operation/prepare','/joint_operation/execute'],
        startup_authorizes_motion=False,initialization='external_explicit_event',
        collision_policy=dict(collision_margin_m=collision_margin_m,vertical_collision_margin_m=vertical_collision_margin_m),
        independent_pick_services=False,legacy_interfaces=False)
    if preview_profile_sha256:
        receipt.update(profile_sha256=preview_profile_sha256, calibration_scope='coarse_preview')
    if binding:
        receipt['position_ranking'] = binding
    (folder/'launch.json').write_text(json.dumps(receipt,indent=2)+'\n')
    map_nodes = [] if external_map else map_observer_nodes(owner,
        use_sim_time=False, sources=map_sources, robot_description=robot_xml,
        robot_description_semantic=semantic_xml, lidar_input_topic=lidar_topic,
        lidar_frame=lidar_frame, require_settled=require_settled,
        deskew_enabled=deskew_enabled, self_mask_padding_m=self_mask_padding_m)
    nodes = [*[Node(**kwargs) for kwargs in map_nodes],
        Node(package='luggage_planning',executable='scene_manager_node.py',name='scene_manager',
            output='screen',parameters=[common,dict(world_frame='world',pickup_object_id='pickup_box',auto_sync=True)]),
        Node(package='luggage_planning',executable='vacuum_controller_node.py',name='vacuum_controller',
            output='screen',parameters=[common,dict(backend=vacuum_backend,observer_payload_mask_barrier=True)]),
        Node(package='luggage_planning',executable='motion_planner_node.py',name='motion_planner',output='screen',
            parameters=[common,kinematics,dict(enable_joint_operation=True,
                operation_state_file=str(folder/'operation_state.json'),operation_evidence_dir=str(folder/'execution'))]),
        Node(package='luggage_planning',executable='joint_operation_prepare_node.py',name='joint_operation_prepare',
            output='screen',parameters=[common,kinematics,dict(**pickup_parameters(pickup), evidence_dir=str(folder/'prepare'),
                search_allowed_orientations=orientations,
                **{key: ParameterValue(value, value_type=str) for key, value in binding.items()})])]
    if study:
        nodes.append(Node(executable='/usr/bin/python3', output='screen',
            arguments=['-m', 'luggage_planning.joint_operation.study_node'],
            parameters=[common, kinematics, dict(**pickup_parameters(pickup),
                evidence_dir=str(folder/'plane-study'))]))
    for executable,name in (('grasp_local_check_node','grasp_local_check'),
                            ('snapshot_joint_path_node','snapshot_joint_path'),
                            ('validate_route_node','validate_route_v2')):
        nodes.append(Node(package='luggage_planning',executable=executable,name=name,output='screen',
            parameters=[common,kinematics]))
    return nodes
