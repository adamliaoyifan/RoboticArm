"""Humble hardware graph for joint operation and isolated diagnostics.

hardware_packing.launch.py selects the measured site without an atlas.
Isolated planning uses only the historical deploy_update pair in plan-only
mode. The planning host owns the pickup session even with remote perception.
"""

from __future__ import annotations

import os

import yaml

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    SetLaunchConfiguration,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, EqualsSubstitution, LaunchConfiguration
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _bool_text(value):
    return str(value).strip().lower() in ("true", "1", "yes", "on")


def _plan_only(context):
    return _bool_text(LaunchConfiguration("plan_only", default="false").perform(context))


def _joint_pipeline(context):
    return LaunchConfiguration('planning_pipeline', default='isolated_pick').perform(context)=='joint_operation'


def _external_map(context):
    return LaunchConfiguration('map_owner', default='local').perform(context) == 'external'


def _external_preview(context):
    return (_joint_pipeline(context) and _plan_only(context) and _external_map(context)
            and LaunchConfiguration('operation_search_mode', default='legacy').perform(context) == 'canonical')


def _ranker_overrides(context):
    """Resolve an explicit native reset before the generic profile merge loses its origin."""
    from luggage_planning.deploy.ranker_launch import ranker_overrides
    values = context.launch_configurations
    overrides = ranker_overrides(values.get('operation_position_ranker'), values.get('operation_policy_weights'))
    return [SetLaunchConfiguration(key, value) for key, value in overrides.items()]


def _resolve_hardware_profile(context, defaults, profile, overrides):
    """Keep isolated pick independent. Packing inherits the installed arm settings."""
    from luggage_description.operation_defaults import (
        ARM_OPERATION_PROFILE, FrozenOperation, resolve_operation)
    from luggage_description.runtime_profile import PROFILE_SENTINEL, load_profile, resolve_profile

    pipeline = overrides['planning_pipeline']
    if pipeline == PROFILE_SENTINEL:
        pipeline = profile.get('planning_pipeline', defaults['planning_pipeline'])
    if pipeline != 'joint_operation':
        return resolve_profile(defaults, profile, overrides)

    arm = load_profile(ARM_OPERATION_PROFILE)
    if arm.get('planning_pipeline') != pipeline:
        raise ValueError('hardware packing requires joint_operation')
    keys = arm.keys() | {'operation_run_dir', 'operation_settled_geometry_calibration_file',
                         'operation_position_ranker', 'operation_policy_weights'}
    resolved = resolve_profile({**defaults, **arm}, profile, overrides)
    if resolved['map_owner'] == 'external' and resolved['occupancy_backend'] != 'observer':
        raise ValueError('External O cannot be combined with G')
    # The packing include pins the joint route. Inherit its value from the
    # checked base instead of attributing the launcher's pin to the operator.
    for name in (keys & profile.keys()) - {'planning_pipeline'}:
        arm[name] = profile[name]
        arm.sources[name] = profile.sources[name]
    cli = {key: overrides[key] for key in (keys & overrides.keys()) - {'planning_pipeline'}}
    config = resolve_operation(get_package_share_directory('luggage_description'), arm, cli)
    context._operation_config = FrozenOperation(
        {key: config[key] for key in keys}, {key: config.sources[key] for key in keys})
    resolved.update(context._operation_config)
    return resolved


def _profile_defaults(context):
    # Resolve after CLI/profile merging so the pipeline owns the defaults.
    from luggage_description.deploy_manifest import profile_files
    values = context.launch_configurations
    diagnostic = not _joint_pipeline(context) and _bool_text(values["start_planning"])
    files = profile_files(diagnostic)
    actions = []
    for option, key in (("scene_tf_config", "scene"), ("atlas_runtime_config", "atlas_config")):
        if not values[option]:
            package, rel = files[key]
            actions.append(SetLaunchConfiguration(option, os.path.join(get_package_share_directory(package), rel)))
    if values["plan_only"] == "auto":
        actions.append(SetLaunchConfiguration("plan_only", "false" if _joint_pipeline(context) else "true"))
    return actions


def _pipeline_gate(context, *args, **kwargs):
    """Reject mixed owners before any hardware/camera launch action executes."""
    import math
    from pathlib import Path
    pipeline = LaunchConfiguration('planning_pipeline', default='isolated_pick').perform(context)
    if pipeline not in ('isolated_pick','joint_operation'):
        raise ValueError('planning_pipeline must be isolated_pick or joint_operation')
    if LaunchConfiguration('map_owner', default='local').perform(context) not in ('local', 'external'):
        raise ValueError('map_owner must be local or external')
    if _external_map(context):
        if (LaunchConfiguration('occupancy_backend', default='observer').perform(context) != 'observer'
                or LaunchConfiguration('observer_input_mode', default='service').perform(context) != 'service'
                or LaunchConfiguration('observer_cloud_topic', default='').perform(context)
                or LaunchConfiguration('observer_optical_frame', default='').perform(context)):
            raise ValueError('External O cannot be combined with G or a local cloud subscription')
    if not _joint_pipeline(context):
        if (context.launch_configurations.get('operation_position_ranker', 'native') != 'native'
                or context.launch_configurations.get('operation_policy_weights')):
            raise ValueError('position ranking requires joint_operation')
        if _placement_enabled(context):
            raise ValueError('LEGACY_SEGMENTED_ROUTING_RETIRED: use hardware_packing.launch.py')
        return []
    plan_only = LaunchConfiguration('plan_only', default='false').perform(context)
    if plan_only.strip().lower() not in ('true', 'false', '1', '0', 'yes', 'no', 'on', 'off'):
        raise ValueError('joint_operation requires a boolean plan_only value')
    if _bool_text(LaunchConfiguration('frame_runtime', default='true').perform(context)):
        raise ValueError('joint_operation cannot compose the isolated frame/driver graph; use hardware_packing.launch.py')
    if _placement_enabled(context) or LaunchConfiguration('occupancy_backend',default='observer').perform(context)!='observer':
        raise ValueError('joint_operation hardware owns O; disable independent placement/prior/G owners')
    if not _bool_text(LaunchConfiguration('start_planning',default='true').perform(context)):
        raise ValueError('joint_operation requires its single planning/execution owner')
    # Fail before visiting the executor or camera includes. Composition pins the
    # release again when constructing the Prepare node's parameters and receipt.
    from luggage_planning.deploy.ranker_launch import launch_ranker
    launch_ranker(context.launch_configurations)
    folder = Path(LaunchConfiguration('operation_run_dir',default='').perform(context))
    if not folder.is_absolute() or folder.exists():
        raise ValueError('operation_run_dir must be absolute and fresh')
    for name in ('collision_margin_m','vertical_collision_margin_m'):
        value = float(LaunchConfiguration(name,default='0').perform(context))
        if not math.isfinite(value) or value<0:
            raise ValueError('finite nonnegative '+name+' required')
    return []


def _execution_gate(context, *args, **kwargs):
    """Plan-only launch must not start the CPS hardware owner."""
    if _plan_only(context):
        return [SetLaunchConfiguration("start_executor", "false")]
    return []


def _placement_enabled(context):
    return any(LaunchConfiguration(name, default="false").perform(context).strip().lower()
               not in ("false", "0", "no", "off")
               for name in ("start_placement", "start_placement_prior"))


def _frame_runtime_params(context):
    """ST09 F21 identity/peer parameters for the hardware-plan-only chain.

    The identity is measured at launch resolution (scene bytes, expanded
    URDF, final SRDF, resolved atlas files). Fails closed on a partial
    enablement; off (default) leaves the graph byte-identical.
    """
    if not _bool_text(LaunchConfiguration("frame_runtime").perform(context)):
        return {}
    off = [name for name in ("start_planning", "start_scene")
           if not _bool_text(LaunchConfiguration(name).perform(context))]
    if off:
        raise RuntimeError(
            "frame_runtime requires the plan/scene chain; disabled here: %s "
            "(no mixed-v2 enablement)" % ", ".join(off))
    import json
    from luggage_description.runtime_graph import (
        HARDWARE_STACK_PEERS, endpoint_registry, identity_endpoints, resolve_peers)
    from luggage_description.runtime_identity import build_identity
    from luggage_description.xacro_robot_with_scene_base import expand_and_patch
    scene = LaunchConfiguration("scene_tf_config").perform(context)
    driver = str(
        LaunchConfiguration("frame_driver_peer").perform(context)
        or "hardware_pick_driver")
    peers = resolve_peers(driver, stack=HARDWARE_STACK_PEERS)
    xacro_path = os.path.join(
        get_package_share_directory("luggage_description"),
        "urdf", "elfin_s20_with_camera.urdf.xacro")
    # Same expansion the robot_description Command performs (hardware
    # plugin defaults; no gz arguments on the real cell).
    urdf_xml, _pose = expand_and_patch(xacro_path, config_path=scene,
                                       xacro_args=[])
    identity = build_identity(
        scene_tf_config=scene,
        calibration_revision=str(
            LaunchConfiguration("frame_calibration_revision").perform(context)
            or "d555_site"),
        urdf_text=urdf_xml,
        srdf_text=_semantic_srdf()["robot_description_semantic"],
        tool_link="suction_contact_frame",
        atlas_files=(LaunchConfiguration("deploy_atlas_npz").perform(context),
                     LaunchConfiguration("deploy_atlas_meta").perform(context)),
        endpoints=identity_endpoints(endpoint_registry(peers)))
    return {
        "frame_runtime": True,
        "frame_identity_json": json.dumps(identity, sort_keys=True),
        "frame_peers": ",".join(peers),
        "frame_scene_revision": identity["scene_revision"],
    }


def _frame_nodes(context, *args, **kwargs):
    """Planning-chain nodes with the frame runtime parameters attached."""
    if not _bool_text(LaunchConfiguration("start_planning", default="true").perform(context)):
        return []
    if _joint_pipeline(context):
        from luggage_description.xacro_robot_with_scene_base import expand_and_patch
        from luggage_planning.deploy.hardware_packing_launch import packing_nodes
        scene = LaunchConfiguration('scene_tf_config').perform(context)
        xml,_ = expand_and_patch(os.path.join(get_package_share_directory('luggage_description'),
            'urdf','elfin_s20_with_camera.urdf.xacro'),config_path=scene,xacro_args=[])
        with open(os.path.join(get_package_share_directory('elfin_moveit_config'),'config','kinematics.yaml')) as stream:
            kinematics = dict(robot_description_kinematics=yaml.safe_load(stream))
        return packing_nodes(scene=scene,robot_xml=xml,semantic_xml=_semantic_srdf()['robot_description_semantic'],
            operation_config=getattr(context, '_operation_config', None),
            atlas_config=LaunchConfiguration('atlas_runtime_config', default='').perform(context),
            manifest_path=LaunchConfiguration('deploy_manifest', default='').perform(context),
            kinematics=kinematics,run_dir=LaunchConfiguration('operation_run_dir').perform(context),
            observer_config=(LaunchConfiguration('observer_config_file',default='').perform(context)
                or os.path.join(get_package_share_directory('uld_occ_observer'),'config','observer.yaml')),
            vacuum_backend='stub' if _plan_only(context) else 'hardware',
            external_map=_external_map(context),
            collision_margin_m=float(LaunchConfiguration('collision_margin_m').perform(context)),
            vertical_collision_margin_m=float(LaunchConfiguration('vertical_collision_margin_m').perform(context)))
    remote_evidence = (
        _bool_text(LaunchConfiguration('remote_pickup_evidence', default='false').perform(context))
        and not _bool_text(LaunchConfiguration('start_perception', default='true').perform(context))
        and not _bool_text(LaunchConfiguration('remote_pickup_debug', default='false').perform(context)))
    frame = _frame_runtime_params(context)
    legacy = not bool(frame.get('frame_runtime', False))
    from luggage_planning.motion.trajectory_timing import (
        JOINT_ACC_LIMIT_RAD, JOINT_VEL_LIMIT_RAD, hardware_joint_limits,
    )
    velocity, acceleration = hardware_joint_limits()
    standalone = {}
    map_nodes = []
    if not legacy:
        owner = _observer_owner(context)
        standalone = dict(observer_geometry_file=owner.geometry_file,
            observer_config_file=owner.observer_config_file)
        if not _external_map(context):
            map_nodes = [_observer_node(context, owner)]
    return [*map_nodes,
        Node(
            package="luggage_planning",
            executable="scene_manager_node.py",
            name="scene_manager",
            output="screen",
            parameters=[{
                "use_sim_time": False,
                "scene_tf_config": LaunchConfiguration("scene_tf_config"),
                "world_frame": "world",
                "pickup_object_id": "pickup_box",
                "auto_sync": True,
                **frame,
            }],
            condition=start_planning_of(context),
        ),
        Node(
            package="luggage_planning",
            executable="waypoint_generator_node.py",
            name="waypoint_generator",
            output="screen",
            parameters=[{
                "use_sim_time": False,
                "scene_tf_config": LaunchConfiguration("scene_tf_config"),
                "world_frame": "world",
                "place_slot_frame": "elfin_base_link",
                "use_perception_approach": False,
                "robot_poses_config": LaunchConfiguration("robot_poses_config"),
                "enable_legacy_interfaces": legacy,
                **standalone,
                **frame,
            }, _robot_description(LaunchConfiguration("scene_tf_config")), _semantic_srdf()],
            condition=start_planning_of(context),
        ),
        Node(
            package="luggage_planning",
            executable="motion_planner_node.py",
            name="motion_planner",
            output="screen",
            parameters=[{
                "use_sim_time": False,
                "scene_tf_config": LaunchConfiguration("scene_tf_config"),
                "hardware_pickup": True,
                "frame_scene_revision": LaunchConfiguration("deploy_scene_revision", default=""),
                "atlas_runtime_config": LaunchConfiguration(
                    "atlas_runtime_config"),
                "robot_poses_config": LaunchConfiguration("robot_poses_config"),
                "default_observe_pose": LaunchConfiguration("observe_pose_name"),
                "named_pose_duration": 8.0,
                "named_pose_max_vel": velocity,
                "remote_pickup_evidence": remote_evidence,
                "velocity_scaling": velocity / JOINT_VEL_LIMIT_RAD,
                "acceleration_scaling": acceleration / JOINT_ACC_LIMIT_RAD,
                "fjt_action": "/elfin_arm_controller/follow_joint_trajectory",
                "enable_legacy_interfaces": legacy,
                **standalone,
                **frame,
            }, _robot_description(LaunchConfiguration("scene_tf_config")), _semantic_srdf()],
            condition=start_planning_of(context),
        ),
        Node(
            package="luggage_planning",
            executable="vacuum_controller_node.py",
            name="vacuum_controller",
            output="screen",
            parameters=[{
                "use_sim_time": False,
                "backend": "stub" if _plan_only(context) else "hardware",
                "scene_tf_config": LaunchConfiguration("scene_tf_config"),
                "hardware_pickup": True,
                "frame_scene_revision": LaunchConfiguration("deploy_scene_revision", default=""),
                "seal_timeout_sec": 8.0,
                "observer_payload_mask_barrier": _external_map(context),
                "enable_legacy_interfaces": legacy,
                "follow_rate_hz": 10.0,
                **frame,
            }],
            condition=start_planning_of(context),
        ),
    ]


def _observer_owner(context):
    from luggage_mapping.configuration import owner_configuration
    return owner_configuration(backend='observer',
        scene=LaunchConfiguration('scene_tf_config').perform(context),
        resolution_override=LaunchConfiguration('cargo_map_resolution_m', default='').perform(context),
        observer_config=(LaunchConfiguration('observer_config_file', default='').perform(context)
            or os.path.join(get_package_share_directory('uld_occ_observer'),'config','observer.yaml')))


def _observer_node(context, owner):
    mode = LaunchConfiguration('observer_input_mode', default='service').perform(context)
    topic = LaunchConfiguration('observer_cloud_topic', default='').perform(context)
    optical = LaunchConfiguration('observer_optical_frame', default='').perform(context)
    if mode=='subscription' and not (topic and optical):
        raise ValueError('O subscription requires optical cloud topic and frame')
    return Node(package='uld_occ_observer',executable='observer_node',name='uld_occ_observer',
        output='screen',parameters=[dict(use_sim_time=False,geometry_file=owner.geometry_file,
            config_file=owner.observer_config_file,input_mode=mode,cloud_topic=topic,optical_frame=optical)])


def _certification_nodes(context, *args, **kwargs):
    if _joint_pipeline(context):
        return []  # The packing composition owns these exact same backends.
    if not _bool_text(LaunchConfiguration("start_planning").perform(context)):
        return []
    model = [_robot_description(LaunchConfiguration('scene_tf_config')),
        _semantic_srdf(), {'use_sim_time': False}]
    from ament_index_python.packages import get_package_share_directory
    import yaml
    with open(os.path.join(get_package_share_directory('elfin_moveit_config'),
                           'config', 'kinematics.yaml'), encoding='utf-8') as stream:
        kinematics = {'robot_description_kinematics': yaml.safe_load(stream)}
    return [Node(package='luggage_planning', executable=executable,name=name,
                 output='screen',parameters=[*model,kinematics])
        for executable,name in [('validate_route_node','validate_route_v2'),
            ('grasp_local_check_node','isolated_pick_ik'),
            ('snapshot_joint_path_node','isolated_pick_connections')]]


def start_planning_of(context):
    from launch.conditions import IfCondition
    return IfCondition(LaunchConfiguration("start_planning"))


def _deploy_profile_gate(context, *args, **kwargs):
    """Measure the selected cell before visiting the executor or camera."""
    from luggage_description.xacro_robot_with_scene_base import expand_and_patch
    from luggage_planning.deploy.deploy_profile import resolve_deploy_profile, verify_launch_model

    scene = LaunchConfiguration("scene_tf_config").perform(context)
    atlas_cfg = LaunchConfiguration("atlas_runtime_config").perform(context)
    manifest = LaunchConfiguration("deploy_asset_manifest", default="").perform(context)
    planning = _bool_text(LaunchConfiguration("start_planning").perform(context))
    site = _joint_pipeline(context) or not planning
    preview = _external_preview(context) and not manifest
    record = resolve_deploy_profile(
        scene, atlas_cfg, manifest_arg=manifest,
        check_atlas=not preview,
        **({"site": True} if site else {}))
    actions = [SetLaunchConfiguration("scene_tf_config", record["scene_tf_path"]),
               SetLaunchConfiguration("atlas_runtime_config", record["atlas_runtime_config"]),
               SetLaunchConfiguration("deploy_scene_revision", record.get("scene_tf_hash", ""))]
    if "manifest" in record:
        if not site and not _plan_only(context):
            raise ValueError("Historical deploy_update diagnostics require plan_only=true")
        xacro = os.path.join(get_package_share_directory("luggage_description"),
                             "urdf", "elfin_s20_with_camera.urdf.xacro")
        xml, _ = expand_and_patch(xacro, config_path=record["scene_tf_path"], xacro_args=[])
        semantic = _semantic_srdf()["robot_description_semantic"]
        verify_launch_model(record["manifest"], xml, semantic)
        actions.append(SetLaunchConfiguration("deploy_manifest", record["manifest_path"]))
        for key in ("atlas_npz", "atlas_meta"):
            if key in record:
                actions.append(SetLaunchConfiguration("deploy_" + key, record[key]))
    actions.append(LogInfo(msg="[hardware_pick] scene=%s revision=%s manifest=%s" % (
        record["scene_tf_path"], record.get("scene_tf_hash"), record.get("manifest_path", "unused"))))
    return actions


def _semantic_srdf():
    path = os.path.join(
        get_package_share_directory("luggage_description"),
        "config",
        "S20_with_camera.srdf",
    )
    with open(path, "r", encoding="utf-8") as handle:
        xml = handle.read()
    from luggage_description.deploy_manifest import semantic_srdf_text
    xml = semantic_srdf_text(xml)
    return {"robot_description_semantic": xml}


def _robot_description(scene_tf_config):
    helper = os.path.join(
        get_package_prefix("luggage_description"),
        "lib",
        "luggage_description",
        "xacro_robot_with_scene_base",
    )
    xacro_path = os.path.join(
        get_package_share_directory("luggage_description"),
        "urdf",
        "elfin_s20_with_camera.urdf.xacro",
    )
    return {
        "robot_description": ParameterValue(
            Command([helper, " ", xacro_path, " ", scene_tf_config]),
            value_type=str,
        )
    }


def _move_group(context, *args, **kwargs):
    if not _bool_text(LaunchConfiguration("start_planning").perform(context)):
        return []
    if not _bool_text(LaunchConfiguration("use_moveit").perform(context)):
        return []
    from luggage_planning.deploy import production_nodes
    scene = LaunchConfiguration("scene_tf_config").perform(context)
    robot_description = _robot_description(scene)
    try:
        moveit_config = production_nodes.moveit_config(robot_description)
    except ModuleNotFoundError as error:
        if error.name != "moveit_configs_utils":
            raise
        return [
            LogInfo(msg=(
                "[hardware_pick] MoveIt is not installed. Skipping move_group. "
                "Detect-only still works. For plan/pick: sudo apt install "
                "ros-humble-moveit-msgs ros-humble-moveit-configs-utils "
                "ros-humble-moveit-ros-move-group ros-humble-moveit-planners-ompl "
                "ros-humble-moveit-kinematics ros-humble-moveit-simple-controller-manager"
            ))
        ]
    params = dict(moveit_config.to_dict())
    moveit_env = {}
    if _external_preview(context):
        params.pop("moveit_simple_controller_manager", None)
        params["disable_capabilities"] = "move_group/MoveGroupExecuteTrajectoryAction move_group/MoveGroupMoveAction"
        # Humble 2.5.9 unloads the callback code before rclcpp destroys its callback groups.
        library = os.path.join(get_package_prefix("moveit_ros_move_group"),
                               "lib/libmoveit_move_group_default_capabilities.so.2.5.9")
        if os.path.isfile(library):
            moveit_env["LD_PRELOAD"] = (library + " " + os.getenv("LD_PRELOAD", "")).rstrip()
    # Humble sim yaml uses scalar plugin keys nested under ompl.
    # Jazzy move_group rejects those; overlay the site string-array file.
    if os.environ.get("ROS_DISTRO", "") == "jazzy":
        jazzy_ompl = os.path.join(
            get_package_share_directory("elfin_moveit_config"),
            "config",
            "ompl_planning.jazzy.yaml",
        )
        with open(jazzy_ompl, "r", encoding="utf-8") as handle:
            overlay = yaml.safe_load(handle) or {}
        params.pop("planning_plugin", None)
        params.pop("request_adapters", None)
        ompl = dict(params.get("ompl") or {})
        ompl.pop("planning_plugin", None)
        ompl.pop("request_adapters", None)
        ompl.update(overlay)
        params["ompl"] = ompl
    if _joint_pipeline(context):
        production_nodes.configure_packing_ompl(params["ompl"])
    return [
        Node(
            package="moveit_ros_move_group",
            executable="move_group",
            name="move_group",
            output="screen",
            additional_env=moveit_env,
            parameters=[
                params,
                _semantic_srdf(),
                {
                    "publish_robot_description_semantic": True,
                    "allow_trajectory_execution": not _plan_only(context),
                    "use_sim_time": False,
                },
            ],
        )
    ]


def _launch_description():
    desc_share = get_package_share_directory("luggage_description")
    perc_share = get_package_share_directory("luggage_perception")
    # Resolve only when an enabled include is visited. Launch introspection and
    # plan-only/externally-owned hardware paths do not require this optional
    # package; enabled execution still requires the real installed executor.
    exec_share = FindPackageShare("elfin_trajectory_executor")
    poses = os.path.join(desc_share, "config", "robot_poses.deploy.yaml")
    sim_poses = os.path.join(desc_share, "config", "robot_poses.sim_deploy_update.yaml")
    live_pp = os.path.join(perc_share, "config", "preprocessor_d555_live.yaml")
    site_pp = os.path.join(perc_share, "config", "preprocessor_d555_site.yaml")
    start_perception = IfCondition(LaunchConfiguration("start_perception"))
    start_planning = IfCondition(LaunchConfiguration("start_planning"))
    start_d555 = IfCondition(LaunchConfiguration("start_d555"))
    start_executor = IfCondition(LaunchConfiguration("start_executor"))
    start_scene = IfCondition(LaunchConfiguration("start_scene"))

    return LaunchDescription(
        [
            DeclareLaunchArgument("pickup_in_process", default_value="false"),
            DeclareLaunchArgument("pickup_compatibility_outputs", default_value="false"),
            DeclareLaunchArgument("pickup_evidence_dir", default_value=""),
            DeclareLaunchArgument("pickup_mode", default_value="continuous",
                                  choices=["continuous", "request", "event"]),
            DeclareLaunchArgument(
                "scene_tf_config",
                default_value="",
                description="Defaults to the measured site for packing and the sampled scene for diagnostics.",
            ),
            DeclareLaunchArgument(
                "atlas_runtime_config", default_value="",
                description="Joint operation disables the atlas. Isolated diagnostics require deploy_update.",
            ),
            DeclareLaunchArgument(
                "robot_poses_config",
                default_value=poses,
                description=(
                    "Site pose file for GoToRobotPose. Default is "
                    "robot_poses.deploy.yaml (all entries valid:false, "
                    "observe_pose=current until the cell is measured). "
                    "Do not pass %s on this cell; those pickup_observe "
                    "joints are simulation." % sim_poses
                ),
            ),
            DeclareLaunchArgument(
                "observe_pose_name",
                default_value="current",
                description=(
                    "Default GoToRobotPose name when the goal is empty. "
                    "current/here = stay. pickup_observe requires measured "
                    "values in robot_poses_config."
                ),
            ),
            DeclareLaunchArgument('planning_pipeline',default_value='isolated_pick'),
            DeclareLaunchArgument('operation_run_dir',default_value=''),
            DeclareLaunchArgument('operation_placement_policy',default_value='legacy',choices=['legacy','priority']),
        DeclareLaunchArgument('operation_pipeline_mode',default_value='reference',choices=['reference','deduplicated','prefetched']),
            DeclareLaunchArgument('operation_search_mode',default_value='legacy'),
            DeclareLaunchArgument('operation_position_ranker', default_value='native'),
            DeclareLaunchArgument('operation_policy_weights', default_value=''),
            DeclareLaunchArgument('operation_settled_geometry_policy_file',default_value=''),
            DeclareLaunchArgument('operation_settled_geometry_calibration_file',default_value=''),
            DeclareLaunchArgument('collision_margin_m',default_value='0'),
            DeclareLaunchArgument('vertical_collision_margin_m',default_value='0'),
            DeclareLaunchArgument("use_rviz", default_value="false"),
            DeclareLaunchArgument("use_moveit", default_value="true"),
            DeclareLaunchArgument(
                "start_perception",
                default_value="true",
                description=(
                    "Start the perception role: preprocessor, semantic "
                    "segmenter, semantic point filter, and luggage detector."
                ),
            ),
            DeclareLaunchArgument(
                "remote_pickup_evidence", default_value="false",
                description="Use request-indexed evidence on the external perception host."),
            DeclareLaunchArgument(
                "remote_pickup_debug", default_value="false",
                description="Restore continuous planner depth and semantic cloud debug readers."),
            DeclareLaunchArgument(
                "start_planning",
                default_value="true",
                description=(
                    "Start the planning role: scene manager, waypoint "
                    "generator, motion planner, vacuum controller, and "
                    "MoveIt when use_moveit is true."
                ),
            ),
            DeclareLaunchArgument("start_d555", default_value="true"),
            DeclareLaunchArgument("start_executor", default_value="true"),
            DeclareLaunchArgument(
                "deploy_asset_manifest", default_value="",
                description="Explicit frozen deployment manifest. All file hashes remain strictly checked."),
            DeclareLaunchArgument(
                "plan_only", default_value="auto",
                description="Disable CPS and MoveIt execution and use stub vacuum. Auto selects "
                            "plan-only for isolated diagnostics and execution for joint operation."),
            DeclareLaunchArgument("start_placement_prior", default_value="false",
                description="Retired. Packing requires hardware_packing.launch.py."),
            DeclareLaunchArgument('occupancy_backend', default_value='observer',
                                  choices=['observer', 'grid_g']),
            DeclareLaunchArgument('map_owner', default_value='local', choices=['local', 'external'],
                                  description='Use external with the Orin LiDAR map. Readers still validate local configuration.'),
            DeclareLaunchArgument('observer_config_file', default_value='',
                description='Empty selects the installed O owner configuration.'),
            DeclareLaunchArgument('observer_input_mode', default_value='service',
                                  choices=['service', 'subscription']),
            DeclareLaunchArgument('observer_cloud_topic', default_value=''),
            DeclareLaunchArgument('observer_optical_frame', default_value=''),
            DeclareLaunchArgument("cargo_map_resolution_m", default_value="",
                                  description="Shared OCC/surface spacing; startup-only."),
            DeclareLaunchArgument("start_placement", default_value="false",
                description="Retired. Packing requires hardware_packing.launch.py."),
            DeclareLaunchArgument(
                "start_scene",
                default_value="true",
                description=(
                    "scene_hardware (RSP + container TF). Set false when "
                    "record_site already publishes the same tree."
                ),
            ),
            DeclareLaunchArgument(
                "preprocessor_config",
                default_value=site_pp,
                description=(
                    "实机 preprocessor. Default B is "
                    "preprocessor_d555_site.yaml (motion_gate off). "
                    "Profile A (motion_gate on) is preprocessor_config:=%s. "
                    "Do not use preprocessor_d555_replay.yaml for live pick "
                    "(use_sim_time true)." % live_pp
                ),
            ),
            DeclareLaunchArgument(
                "use_compressed",
                default_value="false",
                description=(
                    "false: preprocessor subscribes mapped raw "
                    "/camera/d555/.../image_raw. true: JPEG/PNG "
                    "image_raw/compressed (old bags and recorders only)."
                ),
            ),
            DeclareLaunchArgument(
                "publish_overlay",
                default_value="true",
                description=(
                    "Publish /luggage/semantic/overlay. semantic_segmenter.yaml "
                    "sets this false for sim-eval CPU hygiene; site detect "
                    "needs the image. Pass publish_overlay:=false to drop it."
                ),
            ),
            DeclareLaunchArgument("semantic_device", default_value="cuda"),
            DeclareLaunchArgument(
                "max_rate_hz",
                default_value="0.0",
                description=(
                    "YOLO cap. 0 follows the camera (~15 Hz). "
                    "A positive value drops frames closer than 1/max_rate_hz."
                ),
            ),
            DeclareLaunchArgument(
                "execution_backend",
                default_value="waypoint",
                description=(
                    "Real executor backend. Production pick stays waypoint; "
                    "servo_j is opt-in for hardware gates only."
                ),
            ),
            DeclareLaunchArgument(
                "servo_j_servo_time",
                default_value="0.02",
                description="ServoJ fixed-grid period (s). Used only when backend=servo_j.",
            ),
            DeclareLaunchArgument(
                "servo_j_lookahead_time",
                default_value="0.1",
                description="ServoJ lookahead (s). Used only when backend=servo_j.",
            ),
            DeclareLaunchArgument("robot_ip", default_value="192.168.0.10"),
            DeclareLaunchArgument("robot_port", default_value="10003"),
            DeclareLaunchArgument(
                "color_profile",
                default_value="640,360,15",
                description="D555 RGB profile. Do not use 896x504@30.",
            ),
            DeclareLaunchArgument(
                "depth_profile",
                default_value="640,360,15",
                description="D555 depth profile. Match colour.",
            ),
            LogInfo(
                msg=(
                    "[hardware_pick] No Gazebo. e-stop person required. "
                    "Plan-only uses an external joint source. "
                    "Ctrl+C does not BlackOut. Observe pose default=current "
                    "(no sim pickup_observe swing)."
                )
            ),
            # ST09-PD: resolve the deploy profile before any node starts;
            # a missing/ambiguous/sim-named/hash-mismatched asset fails
            # the whole launch instead of starting on the wrong cell.
            OpaqueFunction(function=_profile_defaults),
            OpaqueFunction(function=_pipeline_gate),
            OpaqueFunction(function=_deploy_profile_gate),
            OpaqueFunction(function=_execution_gate),
            Node(package="luggage_planning", executable="hardware_pickup_session.py",
                 name="hardware_pickup_session", output="screen",
                 parameters=[{"scene_tf_config": LaunchConfiguration("scene_tf_config")}]),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    [exec_share, "/launch/jazzy_real.launch.py"]
                ),
                launch_arguments={
                    "robot_ip": LaunchConfiguration("robot_ip"),
                    "robot_port": LaunchConfiguration("robot_port"),
                    "default_velocity_deg": "18.0",
                    "max_velocity_deg": "18.0",
                    "command_acceleration_deg": "20.0",
                    "execution_backend": LaunchConfiguration("execution_backend"),
                    "servo_j_servo_time": LaunchConfiguration("servo_j_servo_time"),
                    "servo_j_lookahead_time": LaunchConfiguration(
                        "servo_j_lookahead_time"
                    ),
                }.items(),
                condition=start_executor,
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(desc_share, "launch", "scene_hardware.launch.py")
                ),
                launch_arguments={
                    "scene_tf_config": LaunchConfiguration("scene_tf_config"),
                    "use_rviz": LaunchConfiguration("use_rviz"),
                    "use_sim_time": "false",
                }.items(),
                condition=start_scene,
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    [exec_share, "/launch/d555_rgbd.launch.py"]
                ),
                launch_arguments={
                    "color_profile": LaunchConfiguration("color_profile"),
                    "depth_profile": LaunchConfiguration("depth_profile"),
                }.items(),
                condition=start_d555,
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(perc_share, "launch", "pick_observe.launch.py")),
                launch_arguments={
                    "use_sim_time": "false",
                    "hardware_pickup": "true",
                    "cloud_max_age_sec": "30.0",
                    "estimate_retry_count": "6",
                    "estimate_retry_period_sec": "2.0",
                    "top_surface_mode": "dynamic",
                    "publish_suction_top_domain": EqualsSubstitution(
                        LaunchConfiguration("planning_pipeline"), "joint_operation"),
                    "d555_compressed_override": LaunchConfiguration("use_compressed"),
                    **{name: LaunchConfiguration(name) for name in (
                        "scene_tf_config", "preprocessor_config", "pickup_mode",
                        "pickup_in_process", "pickup_compatibility_outputs", "pickup_evidence_dir", "semantic_device",
                        "publish_overlay", "max_rate_hz")},
                }.items(),
                condition=start_perception,
            ),
            DeclareLaunchArgument(
                "frame_runtime",
                default_value="true",
                description=(
                    "ST09: typed v2 runtime chain on the plan/scene nodes "
                    "(identity heartbeats + readiness gating)."
                ),
            ),
            DeclareLaunchArgument(
                "frame_calibration_revision",
                default_value="d555_site",
                description="Calibration identity label for the runtime identity.",
            ),
            DeclareLaunchArgument(
                "frame_driver_peer",
                default_value="hardware_pick_driver",
                description="Driver node name joining the v2 graph as client.",
            ),
            OpaqueFunction(function=_frame_nodes),
            OpaqueFunction(function=_certification_nodes),
            OpaqueFunction(function=_move_group),
        ]
    )


def generate_launch_description():
    from luggage_description.launch_profile import with_profile
    profiled = with_profile(_launch_description(), resolver=_resolve_hardware_profile)
    return LaunchDescription([OpaqueFunction(function=_ranker_overrides), *profiled.entities])
