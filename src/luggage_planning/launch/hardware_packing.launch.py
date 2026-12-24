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
from luggage_description.runtime_profile import PROFILE_SENTINEL


def generate_launch_description():
    path = Path(get_package_share_directory('luggage_planning'))/'launch/hardware_pick.launch.py'
    return LaunchDescription([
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
        DeclareLaunchArgument('operation_search_mode', default_value=PROFILE_SENTINEL),
        DeclareLaunchArgument('operation_settled_geometry_policy_file', default_value=PROFILE_SENTINEL),
        DeclareLaunchArgument('operation_settled_geometry_calibration_file', default_value=PROFILE_SENTINEL),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),launch_arguments={
            'planning_pipeline':'joint_operation','frame_runtime':'false',
            'profile_config':LaunchConfiguration('profile_config'),
            'scene_tf_config':LaunchConfiguration('scene_tf_config'),
            'deploy_asset_manifest':LaunchConfiguration('deploy_asset_manifest'),
            'plan_only':LaunchConfiguration('plan_only'),
            'map_owner':LaunchConfiguration('map_owner'),
            'operation_run_dir':LaunchConfiguration('operation_run_dir'),
            'operation_position_ranker':LaunchConfiguration('operation_position_ranker'),
            'operation_policy_weights':LaunchConfiguration('operation_policy_weights'),
            'operation_pipeline_mode':LaunchConfiguration('operation_pipeline_mode'),
            'operation_placement_policy':LaunchConfiguration('operation_placement_policy'),
            'operation_search_mode':LaunchConfiguration('operation_search_mode'),
            'operation_settled_geometry_policy_file':LaunchConfiguration('operation_settled_geometry_policy_file'),
            'operation_settled_geometry_calibration_file':LaunchConfiguration('operation_settled_geometry_calibration_file'),
        }.items()),
    ])
