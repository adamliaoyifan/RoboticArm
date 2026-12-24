"""Real-cell production packing entry. Starts services, never a packing action.

Use hardware_pick.launch.py for the explicitly isolated pick/debug tool. The
complete-operation profile owns its O map, native planners and one executor.
Actual movement still requires PrepareJointOperationV2 then ExecuteJointOperationV2.
"""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from luggage_description.operation_defaults import ARM_OPERATION_PROFILE
from luggage_description.runtime_profile import PROFILE_SENTINEL, load_profile


def generate_launch_description():
    path = Path(get_package_share_directory('luggage_planning'))/'launch/hardware_pick.launch.py'
    arguments = [
        DeclareLaunchArgument('operation_run_dir',description='Fresh absolute evidence directory; no startup motion'),
        DeclareLaunchArgument('profile_config', default_value='',
                              description='Optional site overrides for the installed arm_operation_shared.yaml.'),
        DeclareLaunchArgument('scene_tf_config', default_value=PROFILE_SENTINEL,
                              description='Defaults to scene_tf_site_20261210.yaml.'),
        DeclareLaunchArgument('deploy_asset_manifest', default_value=PROFILE_SENTINEL,
                              description='Frozen site_asset_manifest.yaml with atlas_enabled=false.'),
        DeclareLaunchArgument('plan_only', default_value=PROFILE_SENTINEL,
                              description='Disable CPS and MoveIt execution and use stub vacuum. Inherit the hardware profile when omitted.'),
        DeclareLaunchArgument('map_owner', default_value=PROFILE_SENTINEL,
                              description='local (default) or external. CLI overrides the hardware profile.'),
        DeclareLaunchArgument('operation_position_ranker', default_value=PROFILE_SENTINEL,
                              description='Position ordering: native, learned or hybrid.'),
        DeclareLaunchArgument('operation_policy_weights', default_value=PROFILE_SENTINEL,
                              description='Absolute model.safetensors path for learned or hybrid ordering.'),
        DeclareLaunchArgument('operation_placement_policy', default_value=PROFILE_SENTINEL,
                              choices=[PROFILE_SENTINEL, 'legacy', 'priority']),
        DeclareLaunchArgument('operation_pipeline_mode', default_value=PROFILE_SENTINEL,
                              choices=[PROFILE_SENTINEL, 'reference', 'deduplicated', 'prefetched']),
        DeclareLaunchArgument('operation_settled_geometry_calibration_file', default_value=PROFILE_SENTINEL),
    ]
    declared = {item.name for item in arguments}
    arm_keys = load_profile(ARM_OPERATION_PROFILE).keys() - declared - {'planning_pipeline'}
    arguments.extend(DeclareLaunchArgument(key, default_value=PROFILE_SENTINEL) for key in sorted(arm_keys))
    forwarded = {item.name: LaunchConfiguration(item.name) for item in arguments}
    forwarded.update(planning_pipeline='joint_operation', frame_runtime='false')
    return LaunchDescription([
        *arguments,
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)), launch_arguments=forwarded.items()),
    ])
