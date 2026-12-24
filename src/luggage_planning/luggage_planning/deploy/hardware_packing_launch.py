"""Explicit O real-cell packing composition; default occupancy input is LiDAR.

The physical executor, MoveIt, TF and measured perception are supplied by the
existing hardware bringup. This module replaces its independent pick planners
with the complete-operation owner. Initialization remains an explicit measured
or operator event, never an invented empty map at launch.
"""
import json
from pathlib import Path

from launch_ros.actions import Node
from scipy.spatial.transform import Rotation

from luggage_description.hardware_operation import HARDWARE_CLOCK_RESTRICTIONS
from luggage_description.operation_defaults import FrozenOperation, operation_observer_options
from luggage_description.operation_ratios import OperationRatios
from luggage_description.scene_tf_config_utils import load_scene_tf_config, world_transform
from luggage_description.runtime_identity import scene_revision_from_path
from luggage_mapping.configuration import owner_configuration
from luggage_mapping.composition import map_observer_nodes
from luggage_planning.deploy import production_nodes
from luggage_planning.deploy.operation_parameters import (
    connection_selection, motion_parameters, operation_path_cache_directory, prepare_parameters)
from luggage_planning.joint_operation.atlas_activation import require_atlas_disabled
from luggage_planning.deploy.ranker_launch import launch_ranker, ranker_binding


def packing_nodes(*, scene, robot_xml, semantic_xml, kinematics, run_dir,
                  observer_config, vacuum_backend, collision_margin_m, vertical_collision_margin_m,
                  operation_config=None, search_mode='legacy', pipeline_mode='reference', placement_policy='legacy',
                  settled_geometry_policy_file='', settled_geometry_calibration_file='',
                  map_sources='lidar', lidar_topic='/livox/lidar', lidar_frame='livox_frame',
                  require_settled=False, deskew_enabled=True, self_mask_padding_m=None,
                  external_map=False, resolution_override='', atlas_config='', manifest_path='', position_ranker='native', policy_weights=''):
    # Low-level callers may supply an explicit diagnostic configuration.
    # Production passes the frozen operation from the hardware launch resolver.
    prepare, motion, observer, frontend = {}, {}, {}, {}
    connection = None
    if operation_config is not None:
        arm = FrozenOperation({**operation_config, **HARDWARE_CLOCK_RESTRICTIONS},
            {**operation_config.sources, **dict.fromkeys(HARDWARE_CLOCK_RESTRICTIONS, 'hardware_clock')})
        require_atlas_disabled(arm['operation_atlas_mode'])
        if arm['occupancy_backend'] != 'observer':
            raise ValueError('joint_operation hardware owns O')
        map_sources = arm['operation_o_sources']
        resolution_override = arm['cargo_map_resolution_m']
        search_mode = arm['operation_search_mode']
        pipeline_mode = arm['operation_pipeline_mode']
        placement_policy = arm['operation_placement_policy']
        settled_geometry_policy_file = arm['operation_settled_geometry_policy_file']
        settled_geometry_calibration_file = arm['operation_settled_geometry_calibration_file']
        position_ranker = arm['operation_position_ranker']
        policy_weights = arm['operation_policy_weights']
        selection = connection_selection(arm)
        connection = selection.native_parameters
        prepare = prepare_parameters(arm, selection)
        motion = motion_parameters(arm, map_sources)
        observer = operation_observer_options(arm, arm['occupancy_backend'], map_sources,
                                              observer_config=observer_config)
        frontend = dict(payload_mask_padding_m=float(arm['operation_payload_mask_padding_m']))
    if map_sources not in ('rgbd', 'lidar', 'rgbd_lidar'):
        raise ValueError('UNSUPPORTED_MAP_SOURCES')
    if self_mask_padding_m is None:
        self_mask_padding_m = 0.02 if map_sources != 'rgbd' else 0.0
    from luggage_planning.joint_operation.pipeline_configuration import PipelineConfiguration
    PipelineConfiguration(pipeline_mode)
    from luggage_planning.joint_operation.search_configuration import SearchConfiguration
    SearchConfiguration(mode=search_mode,placement_policy=placement_policy)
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
    from luggage_description.deploy_manifest import profile_files
    from luggage_planning.deploy.deploy_profile import default_resolver, load_profile_manifest, verify_launch_model
    resolve = default_resolver()
    atlas_config = atlas_config or resolve(*profile_files(False)["atlas_config"])
    if manifest_path or vacuum_backend == "hardware":
        manifest_path, manifest = load_profile_manifest(scene, atlas_config, manifest_path,
                                                        site=True, resolve=resolve)
        verify_launch_model(manifest, robot_xml, semantic_xml)
        if revision != manifest["scene"]["scene_revision_md5"]:
            raise ValueError('HARDWARE_SCENE_CHANGED')
    folder.mkdir(parents=True)
    owner = owner_configuration(backend='observer',scene=scene,observer_config=observer_config,
        artifact_root=folder/'map_owner', resolution_override=resolution_override, **observer)
    common = dict(use_sim_time=False,frame_runtime=False,frame_scene_revision=revision,
        search_mode=search_mode,pipeline_mode=pipeline_mode,placement_policy=placement_policy,**phase_parameters,
        robot_description=robot_xml,robot_description_semantic=semantic_xml,scene_tf_config=scene,
        container_translation=list(xyz),container_quaternion_xyzw=Rotation.from_euler('xyz',rpy).as_quat().tolist(),
        map_backend='observer',map_static_environment=True,
        observer_geometry_file=owner.geometry_file,observer_config_file=owner.observer_config_file,
        collision_margin_m=collision_margin_m,vertical_collision_margin_m=vertical_collision_margin_m,
        atlas_enabled=False,atlas_mode='disabled',atlas_runtime_config=atlas_config,hardware_pickup=True,
        enable_legacy_interfaces=False)
    receipt = dict(pipeline='joint_operation',entry='hardware_packing',scene_revision=revision,
        phase_geometry=phase_parameters,search_mode=search_mode,pipeline_mode=pipeline_mode,placement_policy=placement_policy,
        deploy_asset_manifest=manifest_path,atlas_enabled=False,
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
    if operation_config is not None:
        common.update(successful_path_cache_directory=operation_path_cache_directory(arm),
                      support_policy=arm['operation_support_policy'],
                      vertical_policy_file=arm['operation_vertical_policy_file'])
        prepare.update(simulation_cpp_decision=arm['operation_cpp_decision'] == 'true')
        receipt.update(resolved=dict(operation_config), setting_sources=dict(operation_config.sources),
                       operation_config_sha256=operation_config.digest,
                       hardware_defaults={key: arm[key] for key in arm if arm.sources[key] == 'hardware_default'},
                       hardware_clock_restrictions=HARDWARE_CLOCK_RESTRICTIONS,
                       issued_plan_lifetime_s=prepare['issued_plan_lifetime_s'],
                       effective_operation=arm.receipt(), config_digest=arm.digest,
                       operation_ratios_sha256=OperationRatios.from_config(arm).digest,
                       elevation_stats=observer['elevation_stats'] or {'enabled': False},
                       support_policy=dict(policy=arm['operation_support_policy'], thresholds=None))
    if binding:
        receipt['position_ranking'] = binding
    (folder/'launch.json').write_text(json.dumps(receipt,indent=2)+'\n')
    map_nodes = [] if external_map else map_observer_nodes(owner,
        use_sim_time=False, sources=map_sources, robot_description=robot_xml,
        robot_description_semantic=semantic_xml, lidar_input_topic=lidar_topic,
        lidar_frame=lidar_frame, require_settled=require_settled,
        deskew_enabled=deskew_enabled, self_mask_padding_m=self_mask_padding_m, **frontend)
    nodes = [*[Node(**kwargs) for kwargs in map_nodes],
        Node(package='luggage_planning',executable='scene_manager_node.py',name='scene_manager',
            output='screen',parameters=[common,dict(world_frame='world',pickup_object_id='pickup_box',auto_sync=True)]),
        Node(package='luggage_planning',executable='vacuum_controller_node.py',name='vacuum_controller',
            output='screen',parameters=[common,dict(backend=vacuum_backend,observer_payload_mask_barrier=True)]),
        Node(**production_nodes.motion_planner(common, kinematics,
            dict(production_nodes.execution_parameters(folder), **motion))),
        Node(**production_nodes.prepare(common, kinematics, folder=folder, binding=binding, options=prepare))]
    nodes.extend(Node(**spec) for spec in production_nodes.native_checks(common, kinematics, connection=connection))
    nodes.append(Node(**production_nodes.validate_route(common, kinematics)))
    return nodes
