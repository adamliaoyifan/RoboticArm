"""Behavioral installed-runtime checks; run through production/run.sh."""
import argparse
import hashlib
import importlib
import importlib.util
import json
from pathlib import Path
import subprocess
from workspace_layout import production_path

ROOT = Path(__file__).resolve().parents[2]
MODULES = (
    'luggage_planning.joint_operation.pipeline_configuration',
    'luggage_planning.joint_operation.scene_key_text',
    'luggage_planning.joint_operation.stop_confirmation',
    'luggage_planning.joint_operation.native_witness_cache',
    'luggage_planning.joint_operation.private_scene_reuse',
    'luggage_planning.joint_operation.suffix_prefetch',
    'luggage_planning.joint_operation.spatial_error_policy',
    'luggage_description.payload_geometry.envelope_accounting',
    'luggage_description.payload_geometry.phase_geometry',
    'luggage_packing.cargo_constraints',
    'luggage_planning.placement_prior.cargo_scene',
    'luggage_planning.joint_operation.cargo_transition',
    'luggage_planning.joint_operation.settled_geometry',
    'luggage_planning.joint_operation.layer_budget_schedule',
    'luggage_planning.joint_operation.proposal_support',
    'uld_occ_observer.srv._apply_cargo_geometry',
    'uld_occ_observer.srv._apply_cargo_state_v2',
    'uld_occ_observer.srv._read_cargo_geometry',
    'luggage_planning.joint_operation.position_batches',
    'luggage_planning.joint_operation.batched_planner',
    'luggage_planning.joint_operation.batch_schedule',
    'luggage_planning.joint_operation.incremental_memory',
    'luggage_planning.joint_operation.bound_target_prefilter',
    'luggage_planning.joint_operation.connection_configuration',
    'luggage_planning.joint_operation.connection_session',
    'luggage_planning.joint_operation.aperture_crossings',
    'luggage_planning.joint_operation.aperture_guidance',
    'luggage_sim_runtime.operation_connection_launch',
    'luggage_planning.motion.certification_sampling',
    'luggage_description.atlas_model_identity',
    'luggage_planning.joint_operation.atlas_qualification',
    'luggage_planning.joint_operation.atlas_activation',
    'luggage_planning.joint_operation.atlas_configuration',
    'luggage_perception.cargo_dense_projection',
    'luggage_packing.placement_map_inputs',
    'luggage_mapping.observer',
    'luggage_mapping.snapshot',
    'luggage_mapping.grid_g_snapshot',
    'luggage_mapping.grid_g',
    'luggage_mapping.configuration',
    'luggage_mapping.composition',
    'luggage_mapping.regions',
    'luggage_planning.deploy.hardware_packing_launch',
    'luggage_planning.joint_operation.place_targets',
    'luggage_planning.standalone.context',
    'luggage_planning.standalone.planner',
    'luggage_planning.standalone.probe',
    'luggage_planning.standalone.select',
    'luggage_planning.isolated_pick.planner',
    'luggage_planning.isolated_pick.service',
    'luggage_planning.isolated_pick.attachment_scene',
    'luggage_planning.joint_operation.single_path_certification',
    'luggage_description.payload_geometry.attachment_geometry',
    'luggage_description.payload_geometry.payload_envelope',
    'luggage_packing.attachment_geometry_adapter',
    'luggage_planning.joint_operation.prepare_node',
    'luggage_planning.joint_operation.candidate_geometry',
    'luggage_planning.joint_operation.contact_search',
    'luggage_planning.joint_operation.placement_frontier',
    'luggage_planning.joint_operation.compact_layout',
    'luggage_planning.joint_operation.priority_placement',
    'luggage_planning.joint_operation.search_schedule',
    'luggage_planning.joint_operation.search_steps',
    'luggage_planning.joint_operation.search_types',
    'luggage_planning.joint_operation.phase_endpoints',
    'luggage_planning.joint_operation.search_keys',
    'luggage_planning.joint_operation.search_session',
    'luggage_planning.joint_operation.shared_search_ports',
    'luggage_planning.joint_operation.shared_planner',
    'luggage_planning.joint_operation.native_work',
    'luggage_planning.joint_operation.joint_planner',
    'luggage_planning.joint_operation.joint_candidate_work',
    'luggage_planning.joint_operation.work_dispatch',
    'luggage_planning.joint_operation.work_queue',
    'luggage_planning.joint_operation.box_ledger',
    'luggage_planning.joint_operation.safe_skip',
    'luggage_planning.joint_operation.recovery_geometry',
    'luggage_planning.joint_operation.recovery_planner',
    'luggage_planning.joint_operation.recovery_motion',
    'luggage_planning.joint_operation.recovery_ports',
    'luggage_planning.joint_operation.skip_execution',
    'luggage_gazebo.pickup_removal',
    'luggage_sim_runtime.operation_skip',
    'luggage_planning.joint_operation.preparation_search_policy',
    'luggage_planning.joint_operation.search_configuration',

    'luggage_planning.joint_operation.orientations',
    'luggage_planning.joint_operation.placement_coverage',
    'luggage_planning.joint_operation.remaining_space',
    'luggage_planning.joint_operation.hull_boundary_voxels',
    'luggage_planning.joint_operation.search_accounting',
    'luggage_planning.joint_operation.admission_replay',
    'luggage_planning.joint_operation.admission_audit',
    'luggage_planning.joint_operation.map_inputs',
    'luggage_planning.joint_operation.local_branch_search',
    'luggage_planning.joint_operation.aperture_geometry',
    'luggage_planning.joint_operation.aperture_tool_geometry',
    'luggage_planning.joint_operation.aperture',
    'luggage_planning.joint_operation.scene_admission',
    'luggage_planning.joint_operation.preparation_profile',
    'luggage_planning.joint_operation.preparation_refresh',
    'luggage_planning.joint_operation.search_evidence',
    'luggage_planning.joint_operation.contact_observation',
    'luggage_planning.joint_operation.pickup_observation',
    'luggage_planning.joint_operation.view_proposals',
    'luggage_planning.joint_operation.view_scene',
    'luggage_planning.joint_operation.view_motion',
    'luggage_planning.joint_operation.view_context',
    'luggage_planning.joint_operation.view_budget',
    'luggage_planning.joint_operation.view_execution',
    'luggage_planning.joint_operation.view_execution_ports',
    'luggage_planning.joint_operation.view_owner',
    'luggage_planning.joint_operation.view_certification',
    'luggage_planning.joint_operation.rpc',
    'luggage_planning.joint_operation.runtime',
    'luggage_planning.joint_operation.runtime_ports',
    'luggage_planning.joint_operation.observer',
    'luggage_description.cargo_grid_parameters',
    'luggage_description.operation_defaults',
    'luggage_description.hardware_operation',
    'luggage_description.operation_timing',
    'luggage_description.runtime_profile',
    'luggage_description.launch_profile',
    'luggage_planning.deploy.operation_parameters',
    'luggage_packing.placement_solver',
    'luggage_packing.placement_query',
    'luggage_packing.selected_pose_admission',
    'luggage_packing.surface_grid',
    'luggage_packing.horizontal_contact_support',
    'luggage_packing.placement_volume_query',
    'luggage_packing.placement_recheck',
    'luggage_planning.placement_prior.requests',
    'luggage_planning.placement_prior.volume',
    'luggage_planning.placement_prior.snapshot',
    'luggage_perception.suction_patch_evaluator',
    'luggage_perception.suction_acquisition_history',
    'luggage_perception.directed_suction_service',
    'luggage_perception.ros_suction_domain',
    'luggage_perception.pickup_view_evidence',
    'luggage_perception.pickup_view_service',
    'luggage_perception.local_pickup',
    'luggage_perception.pickup_window',
    'luggage_perception.ros_pickup_observation',
    'luggage_perception.pickup_evidence',
    'luggage_perception.frozen_suction_observation',
    'luggage_perception.frozen_suction_service',
    'luggage_perception.pickup_view_association',
    'luggage_perception.ros_pickup_association',
    'luggage_perception.stationary_pickup_association',
    'luggage_planning.joint_operation.view_information',
    'luggage_planning.joint_operation.view_reprepare',
    'luggage_planning.joint_operation.view_continuation',
    'luggage_planning.joint_operation.pickup_recovery',
    'luggage_gazebo.rigid_attachment',
    'luggage_gazebo.carry_transition',
    'luggage_sim_runtime.acquisition_capture',
    'luggage_sim_runtime.operation_pickup',
    'luggage_sim_runtime.simulation_pickup_workspace',
    'luggage_sim_runtime.operation_motion',
    'luggage_sim_runtime.startup_observation',
    'luggage_sim_runtime.startup_joint_target',
    'luggage_gazebo.startup_visibility',
    'luggage_sim_runtime.startup_view_inputs',
    'luggage_sim_runtime.startup_view_intent',
    'luggage_sim_runtime.operation_initialization',
    'luggage_mapping.entry_coverage',
    'luggage_sim_runtime.entry_survey',
    'luggage_sim_runtime.entry_view_intent',
    'luggage_sim_runtime.operation_entry_survey',
    'luggage_sim_runtime.sensor_window_progress',
    'luggage_msgs.srv._reprepare_after_pickup_view_v2',
    'luggage_msgs.msg._stationary_pickup_policy_v2',
    'luggage_perception.observer_depth',
    'luggage_perception.observer_lidar',
    'luggage_planning.deploy.production_nodes',
    'luggage_perception.pickup_parameters',
    'luggage_sim_runtime.driver_command',
    'luggage_sim_runtime.newton_operation_launch',
    'luggage_sim_runtime.operation_launch',
    'luggage_sim_runtime.operation_readiness',
    'luggage_sim_runtime.startup_admission', 'luggage_sim_runtime.startup_probe',
    'luggage_sim_runtime.controller_probe', 'luggage_sim_runtime.supervision',
    'luggage_gazebo.depth_dropout_fixture',
    'luggage_gazebo.depth_dropout_port',
    'luggage_gazebo.depth_dropout_evidence',
    'luggage_gazebo.detector_anomaly_events',
    'luggage_planning.planning_contract',
    'luggage_msgs.srv._prepare_joint_operation_v2',
    'luggage_msgs.srv._get_pickup_view_evidence_v2',
    'luggage_msgs.srv._prepare_pickup_view_v2',
    'luggage_msgs.msg._pickup_view_plan_v2',
    'luggage_msgs.msg._prepare_pickup_view_request_v2',
    'luggage_msgs.srv._check_prepared_pickup_view_v2',
    'luggage_msgs.action._execute_pickup_view_v2',
    'luggage_msgs.action._execute_joint_operation_v2',
    'uld_occ_observer.srv._read_cells',
    'uld_occ_observer.srv._initialize_empty',
)
EXECUTABLES = {
    'luggage_planning': ('joint_operation_prepare_node.py', 'motion_planner_node.py',
                         'grasp_local_check_node', 'snapshot_joint_path_node',
                         'validate_route_node', 'trajectory_selector_node.py'),
    'luggage_packing': ('placement_planner_node.py',),
    'luggage_perception': ('cargo_volume_mapper_node.py','observer_depth_node.py','observer_lidar_node.py',
                           'observer_self_mask_node', 'd555_transport_adapter_node.py',
                           'sensor_preprocessor_node.py', 'pickup_pipeline_node.py',
                           'semantic_segmenter_node.py',
                           'semantic_point_filter_node.py', 'luggage_detector_node.py'),
    'luggage_sim_runtime': ('joint_operation_sim_driver.py','controller_manager_probe.py'),
    'luggage_gazebo': ('depth_image_republisher.py', 'mid360_scan_pattern_node.py', 'pickup_box_spawner_node.py', 'rigid_attachment_probe'),
    'uld_occ_observer': ('observer_node',),
}


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def check_module(name, prefix, *, source=None):
    """Import the actual module, then admit its resolved origin and source bytes."""
    try:
        module = importlib.import_module(name)
        path = Path(module.__file__).resolve()
        if not path.is_relative_to(prefix.resolve()):
            return {'name': name, 'passed': False, 'reason': 'WRONG_IMPORT_PREFIX', 'path': str(path)}
        result = {'name': name, 'path': str(path), 'sha256': digest(path), 'passed': True}
        if source is not None and (not source.is_file() or digest(source) != result['sha256']):
            result.update(passed=False, reason='SOURCE_INSTALL_MISMATCH')
        return result
    except Exception as error:
        return {'name': name, 'passed': False, 'reason': 'IMPORT_FAILED',
                'error': f'{type(error).__name__}: {error}'}


def check_executable(prefix, package, name, *, source=None):
    import os
    path = prefix / package / 'lib' / package / name
    result = {'name': f'{package}/{name}', 'path': str(path), 'passed': False}
    if not path.is_file() or not os.access(path, os.X_OK):
        return dict(result, reason='EXECUTABLE_MISSING')
    if not path.resolve().is_relative_to(prefix.resolve()):
        return dict(result, reason='EXECUTABLE_OUTSIDE_PREFIX')
    result.update(passed=True, sha256=digest(path))
    if source is not None and (not source.is_file() or digest(source) != result['sha256']):
        result.update(passed=False, reason='SOURCE_INSTALL_MISMATCH')
    return result


def check_python_syntax(prefix):
    """colcon may copy Python without compiling it; imports cover only a subset."""
    errors=[]
    files=sorted(prefix.rglob('*.py'))
    for path in files:
        try:
            compile(path.read_bytes(),str(path),'exec')
        except (SyntaxError,ValueError,OSError) as error:
            errors.append(dict(path=str(path),reason=type(error).__name__+': '+str(error)))
    return dict(name='installed_python_syntax',kind='python_syntax',
                passed=not errors,files=len(files),errors=errors)


def main():
    from module_layout import load_layout
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prefix', type=Path, default=production_path(ROOT, 'install'))
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists():
        parser.error('output already exists; preserve previous result')
    prefix = args.prefix.resolve()
    from semantic_assets import check as check_semantic_assets
    checks = [check_semantic_assets(prefix)]
    # Backup directories inside an ament prefix are not a rollback store. They
    # can retain retired interfaces and become reachable after overlay edits.
    # Archive them outside the active prefix before removing the exact entries.
    backups = sorted(path.name for path in prefix.glob('*.pre_current_*'))
    checks.append(dict(name='no_install_backup_prefixes', kind='install_hygiene',
                       passed=not backups, unexpected=backups))
    checks.append(check_python_syntax(prefix))
    for package,relative,source in (
        ('gz_ros2_control','lib/libign_ros2_control-system.so',
         production_path(ROOT, 'build')/'gz_ros2_control/libign_ros2_control-system.so'),
        ('gz_ros2_control','lib/libgz_ros2_control-system.so',
         production_path(ROOT, 'build')/'gz_ros2_control/libgz_ros2_control-system.so'),
        ('gz_ros2_control','lib/libgz_hardware_plugins.so',
         production_path(ROOT, 'build')/'gz_ros2_control/libgz_hardware_plugins.so'),
    ):
        installed=prefix/package/relative
        checks.append(dict(name=package+'/'+relative,kind='native_library',
            passed=installed.is_file() and source.is_file() and digest(installed)==digest(source)))
    renderer=prefix/'ignition_rendering_vendor/opt/ignition-rendering6/lib'
    sensor=prefix/'ignition_sensors_vendor/lib/libignition-sensors6-gpu_lidar.so'
    sensor_build=production_path(ROOT, 'build')/'ignition_sensors_vendor/libignition-sensors6-gpu_lidar.so'
    checks.append(dict(name='ignition_sensors_vendor/libignition-sensors6-gpu_lidar.so',kind='native_library',
        passed=sensor.is_file() and sensor_build.is_file() and digest(sensor)==digest(sensor_build)))
    for relative in ('libignition-rendering6.so',
                     'ign-rendering-6/engine-plugins/libignition-rendering6-ogre.so'):
        installed=renderer/relative
        staged=production_path(ROOT, 'build')/'ignition_rendering_vendor/stage'/str(installed).lstrip('/')
        checks.append(dict(name='ignition_rendering_vendor/'+relative,kind='native_library',
            passed=installed.is_file() and staged.is_file() and digest(installed)==digest(staged)))
    for lib_name in ('libuld_occ_observer_core', 'libuld_occ_observer_io'):
        installed_a = prefix/'uld_occ_observer/lib'/(lib_name+'.a')
        source_a = production_path(ROOT, 'build')/'uld_occ_observer'/(lib_name+'.a')
        stale_so = prefix/'uld_occ_observer/lib'/(lib_name+'.so')
        checks.append(dict(name='uld_occ_observer/lib/'+lib_name+'.a', kind='native_library',
            passed=installed_a.is_file() and source_a.is_file() and digest(installed_a)==digest(source_a) and not stale_so.exists(),
            stale_shared_present=stale_so.exists()))
    observer_bin = prefix/'uld_occ_observer/lib/uld_occ_observer/observer_node'
    dynamic_needed = ''
    if observer_bin.is_file():
        dynamic_needed = subprocess.check_output(['readelf', '-d', str(observer_bin)], text=True)
    checks.append(dict(name='uld_occ_observer/observer_node_static_core', kind='native_linkage',
        passed=observer_bin.is_file()
            and 'libuld_occ_observer_core.so' not in dynamic_needed
            and 'libuld_occ_observer_io.so' not in dynamic_needed))
    for module_name,source_name in (
        ('elfin_trajectory_executor.huayan_interface','huayan_interface.py'),
        ('elfin_trajectory_executor.trajectory_executor_node','trajectory_executor_node.py'),
    ):
        checks.append(check_module(module_name,prefix,source=ROOT/
            'deployment_ws/src/elfin_trajectory_executor/elfin_trajectory_executor'/source_name))
    relocated = load_layout(ROOT)
    for name in dict.fromkeys((*MODULES, *relocated.values())):
        package = name.split('.')[0]
        candidate = ROOT/'src'/package/Path(*name.split('.')).with_suffix('.py')
        if name == 'luggage_planning.planning_contract':
            candidate = ROOT/'src/luggage_planning/luggage_planning/planning_contract/__init__.py'
        source = candidate if candidate.is_file() else None
        checks.append(check_module(name, prefix, source=source))
    package_names = {new.rsplit('.', 1)[0] for new in relocated.values()}
    for old in relocated:
        spec = importlib.util.find_spec(old)
        if old in package_names:
            # placement_prior.py became placement_prior/. This name now denotes
            # a package; require that package and absence of the old flat file.
            path = Path(spec.origin).resolve() if spec and spec.origin else None
            passed = bool(path and path.name == '__init__.py' and path.is_relative_to(prefix)
                          and not (path.parent.parent/(path.parent.name+'.py')).exists())
        else:
            passed = spec is None
        checks.append(dict(name=old, check='retired_flat_module_absent', passed=passed))
    layout = json.loads((ROOT/'src/luggage_planning/config/python_module_layout.json').read_text())
    for name in layout.get('retired_modules', []):
        try:
            spec = importlib.util.find_spec(name)
        except ModuleNotFoundError:
            spec = None
        checks.append(dict(name=name, check='retired_algorithm_absent', passed=spec is None))
    graph_assets = list((prefix/'luggage_planning/share/luggage_planning/data').rglob('graphs'))
    checks.append(dict(name='retired_graph_assets', passed=not graph_assets,
                       paths=[str(p) for p in graph_assets]))
    for package, names in EXECUTABLES.items():
        for name in names:
            source = ROOT/'src'/package/'scripts'/name if name.endswith('.py') else None
            if name == 'rigid_attachment_probe':
                source = production_path(ROOT, 'build')/'luggage_gazebo/rigid_attachment_probe'
            checks.append(check_executable(prefix, package, name, source=source))
    try:
        from ament_index_python.packages import get_package_prefix, get_package_share_directory
        for package in ('luggage_description', 'luggage_planning', 'luggage_packing',
                        'luggage_perception', 'uld_occ_observer', 'luggage_msgs',
                        'luggage_gazebo', 'luggage_sim_runtime', 'luggage_mapping', 'luggage_orin_bringup'):
            found = Path(get_package_prefix(package)).resolve()
            checks.append({'name': package, 'path': str(found),
                           'passed': found == prefix/package, 'kind': 'ament_package'})
        for package, relative in (
            ('luggage_mapping', 'launch/map_observer.launch.py'),
            ('luggage_orin_bringup', 'launch/orin_mapping.launch.py'),
            ('luggage_perception', 'launch/orin_perception.launch.py'),
            ('luggage_description', 'launch/mid360.launch.py'),
            ('luggage_perception', 'launch/pick_observe.launch.py'),
            ('luggage_planning', 'launch/hardware_packing.launch.py'),
            ('luggage_planning', 'launch/hardware_pick.launch.py'),
            ('luggage_planning', 'launch/joint_operation_prepare.launch.py'),
            ('luggage_planning', 'config/planning_contract/resolved_planning_contract.json'),
            ('luggage_planning', 'config/atlas_runtime_gazebo_operation.yaml'),
            ('luggage_planning', 'data/reachability_atlas_deploy_update_gazebo/operation_atlas_qualification.json'),
            ('luggage_planning', 'data/reachability_atlas_deploy_update_gazebo/operation_atlas_qualification_v2.json'),
            ('luggage_planning', 'data/reachability_atlas_deploy_update_gazebo/s20_container_collision_aware.npz'),
            ('luggage_planning', 'data/reachability_atlas_deploy_update_gazebo/s20_container_collision_aware.yaml'),
            ('luggage_description', 'config/scene_tf_deploy_update.yaml'),
            ('luggage_description', 'config/arm_operation_shared.yaml'),
            ('elfin_control', 'config/elfin_controllers.yaml'),
            ('uld_occ_observer', 'config/observer.yaml'),
        ):
            installed = Path(get_package_share_directory(package))/relative
            workspace = ROOT/'deployment_ws' if package == 'luggage_orin_bringup' else ROOT
            source = workspace/'src'/package/relative
            checks.append({'name': f'{package}/{relative}', 'kind': 'resource',
                           'passed': installed.is_file() and digest(installed) == digest(source)})
    except Exception as error:
        checks.append({'name': 'ament_lookup', 'passed': False, 'error': str(error)})
    result = {'prefix': str(prefix), 'passed': all(item['passed'] for item in checks),
              'checks': checks, 'scope': 'installed imports/bytes/lookup; no nodes or model qualification'}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps({'passed': result['passed'], 'checks': len(checks),
                      'failures': [c for c in checks if not c['passed']]}))
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
