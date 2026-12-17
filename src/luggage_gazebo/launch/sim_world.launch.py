"""Gazebo Fortress simulation world for the luggage loading closed loop.

ROS 2 port of the noetic luggage_gazebo/sim_world.launch:

- starts Gazebo Fortress (airport_loading.sdf) through ros_gz_sim,
- publishes scene static TF (container_tf_publisher) and the scene-based
  robot_description (robot_state_publisher),
- spawns pedestal / pickup platform / container from scene_tf.yaml, then
  the S20 arm with D435 + suction panel welded through world_base
  (fixed_world:=true, model pose at the origin; scene pose is on the joint),
  joints at the named observe pose (Noetic spawn_at_observe),
- bridges /clock and activates the two controllers inside gz sim,
- starts MoveIt 2 ``move_group`` (IK / OMPL / cartesian) after the arm
  controller is active. Pose-target pick segments cannot run on raw FJT.

Backend switching stays inside the description: mock runs through
elfin_mvp_bringup/control.launch.py, Fortress runs through this file. Joint
goals still use FollowJointTrajectory; Cartesian / pose targets go through
``move_group``.
"""

import os
import shlex
import xml.etree.ElementTree as ET
import subprocess

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder
from luggage_planning.capture.diagnostic_capture_routes import action_remappings, EXECUTE, FJT

from luggage_description.scene_tf_config_utils import (
    gazebo_container_model,
    gazebo_container_spawn_pose,
    gazebo_pedestal_spawn_pose,
    gazebo_pickup_platform_spawn_pose,
    load_scene_tf_config,
    pedestal_enabled,
    pedestal_config,
    pickup_platform_enabled,
    pickup_platform_config,
)
from luggage_gazebo.platform_model import platform_sdf
from luggage_gazebo.simulation_pickup_workspace import segmenter_parameters, simulation_segmenter_node
from luggage_description.xacro_robot_with_scene_base import expand_and_patch

from luggage_description.pickup_profile import launch_pickup, pickup_parameters
from luggage_description.cargo_grid_parameters import resolve_resolution

WORLD_NAME = "airport_loading"
_PROFILE_SENTINEL = "__profile__"

# Same branches as luggage_description/config/robot_poses.sim_deploy_update.yaml.
# Used only if that YAML is missing; gz_ros2_control must not silently spawn
# on a different wrap than MoveIt/controller.
_FALLBACK_OBSERVE = [3.5702, -1.3263, -1.0965, 3.9564, 1.6234, 0.4522]


def _default_launch_values():
    return {
        "planning_pipeline": "joint_operation",
        "pickup_mode": "continuous",
        "pickup_in_process": "false",
        "occupancy_backend": "observer",
        "operation_lidar_topic": "/livox/lidar",
        "operation_lidar_frame": "livox_frame",
        "operation_o_sources": "rgbd_lidar",
        "operation_lidar_structure_calibration_file": "",
        "operation_lidar_structure_sensor_mount_id": "",
        "operation_lidar_require_settled": "true",
        "operation_lidar_local_surface": "false",
        "operation_lidar_ray_policy": "recorded",
        "operation_lidar_max_joint_velocity_rad_s": "1.5",
        "operation_payload_mask_padding_m": "0.040",
        "operation_run_dir": "",
        "eval_declared_size": "false",
        "operation_prepare_budget_s": "300.0",
        "operation_candidate_limit": "8",
        "operation_max_native_candidates": "16",
        "operation_cpp_decision": "false",
        "operation_search_mode": "legacy",
        "operation_pipeline_mode": "reference",
        "operation_placement_policy": "legacy",
        "operation_position_ranker": "native",
        "operation_policy_weights": "",
        "operation_settled_geometry_policy_file": "",
        "operation_settled_geometry_calibration_file": "",
        "operation_vertical_policy_file": "",
        "operation_path_cache_scope": "shared",
        "operation_search_allowed_orientations": "wdh,dwh",
        "operation_search_session_max_bytes": "1073741824",
        "operation_execution_budget_s": "600.0",
        "operation_connection_max_edge_s": "2.0",
        "operation_connection_backend": "legacy",
        "operation_connection_interface": "v2",
        "operation_connection_random_seed": "0",
        "operation_connection_direct_check": "true",
        "operation_connection_reuse_graph": "false",
        "operation_connection_routing": "ordered",
        "operation_connection_guide_repair_enabled": "true",
        "operation_placement_batch_size": "4",
        "operation_atlas_prefer_branch_quality": "false",
        "operation_atlas_mode": "disabled",
        "operation_max_branch_attempts": "3",
        "operation_max_branch_attempts_per_candidate": "2",
        "operation_max_contact_proposals_per_direction": "2",
        "operation_source_refresh_attempts": "2",
        "operation_post_place_views": "0",
        "operation_post_place_completion_policy": "top_fresh",
        "trajectory_postprocess_backend": "off",
        "observation_postprocess_backend": "off",
        "operation_depth_pixel_stride": "4",
        "operation_depth_max_rate_hz": "0",
        "scene_tf_config": os.path.join(
            get_package_share_directory("luggage_description"),
            "config",
            "scene_tf_deploy_update.yaml",
        ),
        "world_sdf": "",
        "use_moveit": "true",
        "gui": "true",
        "server_render_engine": "ogre2",
        "use_rviz": "true",
        "use_perception": "true",
        "top_surface_mode": "legacy",
        "pickup_policy": "dynamic",
        "suction_contact_model_config": "",
        "preview_suction_file": "",
        "pickup_peak": "",
        "pickup_contact_hash": "",
        "hull_margin": "0.0",
        "structural_search": "false",
        "structural_budget_s": "20.0",
        "min_support_ratio": "0.6",
        "last_result_max_candidates": "24",
        "use_cargo_map": "false",
        "require_confirmed_map": "false",
        # [Volume evidence backend, 2026-11-10] explicit selection for
        # the sim planner: "" keeps the historical topic-surface path
        # (the sim's pre-default-change behavior; NOTE the PRODUCT
        # default is "observer" — the sim passes this through so the
        # observer default cannot silently break a sim without an
        # observer node), "grid_g" = this sim's own cargo map (run
        # with use_cargo_map:=true), "observer" = the observer stack.
        "volume_evidence_source": "",
        # Acceptance-frozen full-ray budget (run09-run16): the node's
        # 2000 default subsamples large fans and thins observed support.
        "cargo_map_max_raycast_points": "20000",
        "use_packing": "false",
        "use_vacuum": "false",
        "use_motion": "false",
        "diagnostic_capture": "false",
        # [joint command boundary capture 2026-10-21] opt-in per-cycle
        # plugin instrumentation (off = zero wiring, zero perturbation).
        "joint_capture_mode": "off",
        "joint_capture_run_dir": "",
        # [placement-prior opt-in 2026-10-19] Read-only prior sidecar
        # (place_prior + grasp/tool local check nodes). OFF = the
        # original flow with zero prior processes; the pack driver's
        # --placement-prior must be set to the SAME value for an actual
        # adoption path.
        "start_placement_prior": "false",
        "atlas_runtime_config": "",
        "atlas_enabled": "false",
        # trajectory_selector route planner: graph or lattice.
        # Route budget is 60 s times this count.
        "box_count": "1",
        # [Functional diagnostic] Per-Select route budget override that
        # reaches the searcher; 0.0 keeps the frozen n*60s contract.
        "attachment_geometry_config": "",
        "cargo_map_resolution_m": "",
        "named_pose_duration": "4.0",
        "named_pose_max_vel": "1.0",
        "velocity_scaling": "0.3",
        "acceleration_scaling": "0.3",
        "use_semantic": "false",
        "semantic_require_backend": "",
        "semantic_clip_vendor_dir": "",
        "semantic_model_name": "",
        "semantic_pydeps_dir": "",
        "visual_kind": "mesh",
        "size_mode": "catalog",
        "box_catalog_config": "",
        "yaw_mode": "",
        "yaw_range": "0.0,0.0",
        "xy_jitter_range": "0.0,0.0",
        "sequence_ids": "",
        "random_seed": "-1",
        "spawn_at_observe": "true",
        "observe_pose_name": "observe",
        # Seconds to wait for /controller_manager after the S20 create before
        # declaring the gz_ros2_control URDF fetch lost and shutting down.
        # Successful startups build it in about 2-4 s; 0 disables the gate.
        "startup_watchdog_sec": "45.0",
        "robot_poses_config": os.path.join(
            get_package_share_directory("luggage_description"),
            "config",
            "robot_poses.sim_deploy_update.yaml",
        ),
        # ST09 F21: the typed v2 runtime chain. On = every peer node
        # publishes its measured RuntimeIdentityV2 and gates effects on
        # graph readiness; requires the full chain (no mixed enablement).
        "frame_runtime": "false",
        "frame_calibration_revision": "urdf-embedded-d435",
        "frame_driver_peer": "motion_occ_driver",
    }


def _resolved_launch_config(context):
    from luggage_description.runtime_profile import load_profile, resolve_profile, launch_text
    from luggage_planning.deploy.ranker_launch import ranker_overrides
    defaults = _default_launch_values()
    profile_path = LaunchConfiguration("profile_config").perform(context)
    overrides = {name: LaunchConfiguration(name).perform(context) for name in defaults}
    overrides.update(ranker_overrides(overrides['operation_position_ranker'],
                                      overrides['operation_policy_weights']))
    resolved = resolve_profile(defaults, load_profile(profile_path), overrides)
    cfg = {name: launch_text(value) for name, value in resolved.items()}
    if any(context.launch_configurations.get(key) for key in ("preview_profile_file", "preview_profile_sha256")):
        raise ValueError("Simulation cannot use hardware camera calibration")
    cfg.update(pickup_parameters(launch_pickup(cfg, environment="sim")))
    return cfg


def _as_bool(value):
    return str(value).strip().lower() in ("1", "true", "yes", "on")


def _joint_capture_env(context):
    """[joint command boundary capture] env wiring, opt-in via launch args.

    mode=off (default) wires nothing. Otherwise the run dir must be fresh
    (the recorder creates it plus ctl/ itself; a non-empty existing dir is
    a loud refusal), and JOINT_CAPTURE_* is set for all children — only the
    instrumented plugin and the vacuum follow-trace hook read them.
    ELFIN_FOLLOW_TRACE lands in the same run dir (context layer).
    """
    cfg = _resolved_launch_config(context)
    mode = str(cfg.get("joint_capture_mode", "off")).strip()
    if mode == "off" or not mode:
        return []
    if mode not in ("armed", "window"):
        raise RuntimeError(
            f"joint_capture_mode must be off|armed|window, got {mode!r}")
    run_dir = str(cfg.get("joint_capture_run_dir", "")).strip()
    if not run_dir:
        raise RuntimeError(
            "joint_capture_run_dir is required when joint_capture_mode != off")
    if os.path.isdir(run_dir) and os.listdir(run_dir):
        raise RuntimeError(
            f"joint_capture_run_dir must be fresh, {run_dir} is not empty")
    follow_trace = os.path.join(run_dir, "follow_trace.jsonl")
    return [
        SetEnvironmentVariable("JOINT_CAPTURE_MODE", mode),
        SetEnvironmentVariable("JOINT_CAPTURE_DIR", run_dir),
        SetEnvironmentVariable("ELFIN_FOLLOW_TRACE", follow_trace),
    ]


def _semantic_asset_paths(cfg):
    """[ST09-I S5.7-6] Semantic assets resolve from the INSTALL overlay.

    Formal runs must not depend on the main workspace, the source tree,
    or the user cache: the CLIP vendor and the YOLO-World checkpoint
    are colcon-installed under the selected install prefix/<pkg>/share and resolved
    through the package share (hashes recorded in the acceptance
    manifest). Explicit launch flags override; empty falls back to the
    share location — NEVER to a bare filename, whose ultralytics
    not-found fallback is a network download.
    """
    share = get_package_share_directory("luggage_perception")
    vendor = str(cfg.get("semantic_clip_vendor_dir") or "").strip() \
        or os.path.join(share, "vendor")
    model = str(cfg.get("semantic_model_name") or "").strip() \
        or os.path.join(share, "models", "yolov8s-world.pt")
    return vendor, model


def _require_semantic_assets(vendor, model):
    """Fail-closed named launch errors for absent semantic assets."""
    if not os.path.isdir(os.path.join(vendor, "clip_pkg")):
        raise RuntimeError(
            "SEMANTIC_VENDOR_MISSING: CLIP vendor incomplete at %s "
            "(need clip_pkg/; expected the colcon-installed package "
            "share copy)" % vendor)
    if not os.path.isfile(model):
        raise RuntimeError(
            "SEMANTIC_WEIGHTS_MISSING: YOLO-World checkpoint absent at "
            "%s (expected the colcon-installed package share copy; a "
            "bare filename would fall back to a network download)" % model)


def _workspace_root():
    """Resolve source workspace for isolated colcon prefixes, old or unified."""
    return os.path.dirname(os.path.dirname(get_package_prefix("luggage_gazebo")))


def _semantic_pydeps_env(cfg):
    """[ST09-I S5.7-6] Candidate-owned frozen Python deps for the segmenter.

    The semantic backend's interpreter-side dependencies (torch +
    ultralytics + their CUDA runtime) live in a candidate-owned frozen
    prefix deployed by scripts/dependencies/deploy_python_deps.sh — NEVER in
    the executing user's ~/.local site (a fresh HOME proved that
    dependency; the user lock 2026-10-03 rejects it). The segmenter
    node ALONE gets the prefix prepended to ITS PYTHONPATH with the
    user site disabled, plus the prefix's cuda lib dirs on ITS
    LD_LIBRARY_PATH — the rest of the stack keeps the overlay/system
    environment (a frozen numpy 2.x must never leak into rclpy nodes
    with numpy-1.x compiled extensions).
    """
    import glob

    pydeps = str(cfg.get("semantic_pydeps_dir") or "").strip()
    if not pydeps:
        ws_root = _workspace_root()
        pydeps = os.path.join(ws_root, "third_party", "python", "pydeps-frozen")
    if not os.path.isfile(os.path.join(pydeps, "DEPLOYED.json")):
        raise RuntimeError(
            "SEMANTIC_PYDEPS_MISSING: frozen python deps prefix absent "
            "at %s (deploy with scripts/dependencies/deploy_python_deps.sh; "
            "the user site is NOT an allowed dependency source)" % pydeps)
    nvidia_libs = sorted(glob.glob(
        os.path.join(pydeps, "nvidia", "*", "lib")))
    return pydeps, nvidia_libs


def _bool_text(value):
    return "true" if _as_bool(value) else "false"


def _csv_floats(text, default):
    if isinstance(text, (list, tuple)):
        parts = list(text)
    else:
        parts = [p.strip() for p in str(text or "").split(",") if p.strip()]
    if len(parts) < 2:
        return [float(default[0]), float(default[1])]
    return [float(parts[0]), float(parts[1])]


def _csv_strings(text):
    if isinstance(text, (list, tuple)):
        parts = [str(p).strip() for p in text if str(p).strip()]
    else:
        parts = [p.strip() for p in str(text or "").split(",") if p.strip()]
    return parts if parts else [""]


def _check_renderer():
    """GPU hard gate: refuse to start Fortress on llvmpipe (see plan)."""
    ws_root = _workspace_root()
    script = os.path.join(ws_root, "scripts", "check_gpu_renderer.sh")
    if not os.path.isfile(script):
        raise RuntimeError("GPU gate script not found: %s" % script)
    result = os.popen("bash %s 2>&1" % script).read()
    if "GPU hard gate passed" not in result:
        raise RuntimeError(
            "GPU hard gate FAILED (renderer is not NVIDIA):\n%s" % result
        )


def _resource_path() -> str:
    """GZ_SIM_RESOURCE_PATH entries for model:// resolution.

    libsdformat rewrites URDF ``package://<pkg>/...`` mesh URIs into
    ``model://<pkg>/...`` during URDF->SDF conversion, so each package's
    ``install/<pkg>/share`` directory must be on the resource path for both
    the arm meshes (elfin_description, luggage_gazebo) and the scene models.
    Pre-scaled suitcase models live under luggage_gazebo/models.
    """
    entries = []
    for pkg in ("elfin_description", "luggage_gazebo", "luggage_description"):
        entries.append(os.path.join(get_package_prefix(pkg), "share"))
    entries.append(
        os.path.join(get_package_share_directory("luggage_gazebo"), "models")
    )
    return ":".join(entries)


def _load_named_pose_joints(poses_path: str, pose_name: str):
    """Return 6 observe-style joint values from robot_poses YAML."""
    with open(poses_path, "r", encoding="utf-8") as handle:
        config = yaml.safe_load(handle)
    pose = config["poses"][pose_name]
    values = [float(v) for v in pose["values"]]
    if len(values) != 6:
        raise ValueError("pose '%s' must have 6 joint values" % pose_name)
    return values


def _initial_joint_xacro_args(cfg):
    """xacro mappings so gz_ros2_control starts at the named pose (or mock defaults)."""
    spawn = _as_bool(cfg["spawn_at_observe"])
    if not spawn:
        return []
    poses_path = cfg["robot_poses_config"]
    pose_name = cfg["observe_pose_name"]
    try:
        values = _load_named_pose_joints(poses_path, pose_name)
    except Exception as exc:
        print(
            "WARN: failed to load pose '%s' from %s (%s); using fallback observe"
            % (pose_name, poses_path, exc)
        )
        values = list(_FALLBACK_OBSERVE)
    return ["initial_joint%d:=%.6f" % (i + 1, values[i]) for i in range(6)]


def _robot_description_param(scene_tf_config: str, initial_joint_args):
    """Gazebo+camera URDF. Shared by robot_state_publisher and move_group.

    MoveItConfigsBuilder would otherwise load the bare S20 xacro (no suction
    / camera). IK to suction_contact_frame needs this expanded model.
    """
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
    # The in-gz controller_manager parses robot_description from RSP, so the
    # hardware plugin must already be GazeboSimSystem here.
    return {
        "robot_description": ParameterValue(
            Command(
                [
                    helper,
                    " ",
                    xacro_path,
                    " ",
                    scene_tf_config,
                    " ",
                    "hardware_plugin:=gz_ros2_control/GazeboSimSystem",
                    " ",
                    "use_gz_sim:=true",
                ]
                + [part for arg in initial_joint_args for part in (" ", arg)]
            ),
            value_type=str,
        )
    }


def _robot_state_publisher_actions(scene_tf_config: str, robot_description,
                                   frame_scene_revision=""):
    return [
        Node(
            package="luggage_description",
            executable="container_tf_publisher",
            name="container_tf_publisher",
            output="screen",
            parameters=[{"scene_tf_config": scene_tf_config,
                         "republish_period": 0.0,
                         "frame_scene_revision": frame_scene_revision}],
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[robot_description],
        ),
    ]


def _gazebo_semantic_description():
    """SRDF that disables suction/camera self-collisions.

    MoveItConfigsBuilder loads elfin_moveit_config/S20.srdf (bare arm). The
    Gazebo URDF adds suction_panel / camera, which FCL then treats as
    colliding with elfin_link6 and planning aborts with error 99999.
    luggage_description's S20_with_camera.srdf has those pairs; robot name
    must be S20 to match the patched URDF.
    """
    path = os.path.join(
        get_package_share_directory("luggage_description"),
        "config",
        "S20_with_camera.srdf",
    )
    with open(path, "r", encoding="utf-8") as handle:
        xml = handle.read()
    xml = xml.replace('name="elfin_s20_with_camera"', 'name="S20"', 1)
    return {"robot_description_semantic": xml}


def _move_group_node(robot_description, use_moveit, diagnostic_capture=False):
    """MoveIt 2 move_group with sim time and the gazebo robot_description."""
    moveit_config = (
        MoveItConfigsBuilder("S20", package_name="elfin_moveit_config")
        .trajectory_execution(
            file_path="config/moveit_controllers.yaml",
            moveit_manage_controllers=False,
        )
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )
    moveit_config.robot_description = robot_description
    return Node(
        package="moveit_ros_move_group",
        executable="move_group",
        name="move_group",
        output="screen",
        remappings=action_remappings(FJT)
        if diagnostic_capture else [],
        parameters=[
            moveit_config.to_dict(),
            _gazebo_semantic_description(),
            {
                "publish_robot_description_semantic": True,
                "allow_trajectory_execution": True,
                "use_sim_time": True,
            },
        ],
        condition=IfCondition(_bool_text(use_moveit)),
    )


def _create_node(model_name: str, sdf_path: str, spawn: dict, *, sdf_xml=None):
    """One ros_gz_sim create process per scene model.

    A single persistent service bridge for /world/<w>/create would die with
    whichever process owned it, so each model gets its own create node that
    brings up (and tears down) its bridge.
    """
    return Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-world", WORLD_NAME,
            *(["-string", sdf_xml] if sdf_xml is not None else ["-file", sdf_path]),
            "-name", model_name,
            "-x", "%.6f" % float(spawn["x"]),
            "-y", "%.6f" % float(spawn["y"]),
            "-z", "%.6f" % float(spawn["z"]),
            "-R", "%.6f" % float(spawn["R"]),
            "-P", "%.6f" % float(spawn["P"]),
            "-Y", "%.6f" % float(spawn["Y"]),
        ],
    )


def _scene_model_actions(scene_tf_config: str, *, container_in_world=False):
    """Spawn pedestal / pickup platform / container from scene_tf.yaml."""
    config = load_scene_tf_config(scene_tf_config)
    gz_share = get_package_share_directory("luggage_gazebo")
    spawns = []
    if pedestal_enabled(config):
        spawns.append(("robot_pedestal", gazebo_pedestal_spawn_pose(config)))
    if pickup_platform_enabled(config):
        spawns.append(("pickup_platform", gazebo_pickup_platform_spawn_pose(config)))
    if not container_in_world:
        spawns.append((gazebo_container_model(config), gazebo_container_spawn_pose(config)))
    actions = []
    for model, spawn in spawns:
        sdf_path = os.path.join(gz_share, "models", model, "model.sdf")
        sdf_xml = None
        if model in ("pickup_platform", "robot_pedestal"):
            fixture = (pickup_platform_config(config) if model == "pickup_platform"
                       else pedestal_config(config))
            link_name = 'platform_link' if model == 'pickup_platform' else 'pedestal_link'
            with open(sdf_path, encoding="utf-8") as template:
                sdf_xml = platform_sdf(
                    template.read(), fixture["size"], link_name=link_name)
        actions.append(_create_node(model, sdf_path, spawn, sdf_xml=sdf_xml))
    return actions


def _robot_create_node(scene_tf_config, initial_joint_args):
    """Welded gz URDF: world_base carries the scene pose; spawn at the origin."""
    xacro_path = os.path.join(
        get_package_share_directory("luggage_description"),
        "urdf",
        "elfin_s20_with_camera.urdf.xacro",
    )
    urdf_xml, _pose = expand_and_patch(
        xacro_path,
        config_path=scene_tf_config,
        xacro_args=[
            "fixed_world:=true",
            "use_gz_sim:=true",
            "hardware_plugin:=gz_ros2_control/GazeboSimSystem",
        ]
        + list(initial_joint_args),
    )
    # Diagnostic only. MoveIt and the frame identity use the unstripped
    # expansion above. This file is what `ros_gz_sim create` spawns.
    strip_token = os.environ.get("ELFIN_GZ_STRIP_PANEL_COLLISION", "").strip()
    if strip_token:
        from luggage_description.gazebo_spawn_collision import (
            strip_link_collision_mesh)
        urdf_xml, removed = strip_link_collision_mesh(
            urdf_xml, "suction_panel", strip_token)
        if removed != 1:
            raise RuntimeError(
                "ELFIN_GZ_STRIP_PANEL_COLLISION=%s removed %d suction "
                "collisions; expected 1, so Gazebo was not started"
                % (strip_token, removed))
    tmp = os.environ.get("TMPDIR", "/tmp")
    urdf_file = os.path.join(tmp, "elfin_s20_gazebo.urdf")
    with open(urdf_file, "w", encoding="utf-8") as handle:
        handle.write(urdf_xml)
    # p04's mask is applied on the converted SDF, not via a link-wide
    # <gazebo> blob: that blob is copied onto every collision of the link.
    converted = subprocess.run(
        ["ign", "sdf", "-p", urdf_file],
        capture_output=True, text=True, timeout=30, check=False)
    if converted.returncode != 0 or not converted.stdout.strip():
        raise RuntimeError(
            "ign sdf -p failed (%s): %s" % (
                converted.returncode, (converted.stderr or "")[:400]))
    from luggage_description.gazebo_spawn_collision import (
        P04_MASK, set_collision_bitmask_for_mesh)
    sdf_xml, masked = set_collision_bitmask_for_mesh(
        converted.stdout, "p04.stl", P04_MASK)
    if masked != 1 and not strip_token:
        raise RuntimeError(
            "p04 collide_bitmask was set on %d collisions; expected 1, "
            "so Gazebo was not started" % masked)
    sdf_file = os.path.join(tmp, "elfin_s20_gazebo.sdf")
    with open(sdf_file, "w", encoding="utf-8") as handle:
        handle.write(sdf_xml)

    return Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-world", WORLD_NAME,
            "-file", sdf_file,
            "-name", "S20",
            "-x", "0",
            "-y", "0",
            "-z", "0",
            "-R", "0",
            "-P", "0",
            "-Y", "0",
        ],
    )


#: Logged immediately before the S20 create action. Startup gates must take
#: this marker as the authoritative stage boundary rather than running their
#: own parameter probe on a separate clock, which is how PF-R7 generation 9
#: expired a 2 s spawn deadline against a probe it did not own.
SPAWN_ROBOT_MARKER = "spawn_robot: create S20"


def _controller_manager_watchdog(timeout_sec):
    """Fail fast when gz_ros2_control never builds the controller manager.

    The plugin fetches the URDF with one non-retrying parameter call (see
    scripts/wait_controller_manager.py). When that call is lost the plugin
    blocks forever and the launch stays superficially alive while both
    spawners burn their 60 s timeouts. Converting that into a named shutdown
    within `timeout_sec` is what lets a caller simply relaunch.
    """
    return ExecuteProcess(
        cmd=[
            "python3",
            os.path.join(
                get_package_prefix("luggage_gazebo"),
                "lib", "luggage_gazebo", "wait_controller_manager.py",
            ),
            "--timeout-sec", str(timeout_sec),
        ],
        name="wait_controller_manager",
        output="screen",
    )


def _spawn_scene_and_robot(scene_tf_config, initial_joint_args,
                           watchdog_sec=0.0, *, container_in_world=False):
    """Spawn pedestal/platform/container first, then the welded arm (Noetic order)."""
    scene_nodes = _scene_model_actions(scene_tf_config, container_in_world=container_in_world)
    robot = _robot_create_node(scene_tf_config, initial_joint_args)
    spawn_actions = [LogInfo(msg=SPAWN_ROBOT_MARKER), robot]

    watchdog = []
    if watchdog_sec > 0:
        cm_watchdog = _controller_manager_watchdog(watchdog_sec)
        watchdog = [
            RegisterEventHandler(
                OnProcessExit(target_action=robot, on_exit=[cm_watchdog])
            ),
            RegisterEventHandler(
                OnProcessExit(
                    target_action=cm_watchdog,
                    on_exit=_shutdown_unless_clean_exit,
                )
            ),
        ]

    if not scene_nodes:
        return spawn_actions + watchdog
    return scene_nodes + [
        RegisterEventHandler(
            OnProcessExit(target_action=scene_nodes[0], on_exit=spawn_actions)
        )
    ] + watchdog


def _shutdown_unless_clean_exit(event, context):
    """Shut the launch down when the watchdog reports a startup failure."""
    del context
    if getattr(event, "returncode", 0) == 0:
        return []
    return [
        LogInfo(msg="sim_world startup aborted: controller manager absent"),
        EmitEvent(event=Shutdown(reason="plugin_urdf_not_received")),
    ]


def _frame_runtime_params(cfg, scene_tf_config, initial_joint_args):
    """Identity + peer parameters for the v2 runtime chain, or ``{}``.

    The identity is measured at launch resolution time (scene bytes,
    expanded URDF, final SRDF, resolved atlas files) — never declared.
    Fails closed on a partial enablement: the v2 chain is all or nothing.
    """
    if not _as_bool(cfg["frame_runtime"]):
        return {}
    off = [name for name in ("use_motion", "use_cargo_map", "use_packing",
                             "use_vacuum") if not _as_bool(cfg[name])]
    if off:
        raise RuntimeError(
            "frame_runtime requires the full v2 chain; disabled here: %s "
            "(no mixed-v2 enablement)" % ", ".join(off))
    import json
    from luggage_description.runtime_graph import (
        endpoint_registry, identity_endpoints, resolve_peers)
    from luggage_description.runtime_identity import build_identity
    from luggage_planning.atlas.runtime import (
        load_atlas_runtime_for_scene, resolve_atlas_files)
    peers = resolve_peers(cfg["frame_driver_peer"])
    xacro_path = os.path.join(
        get_package_share_directory("luggage_description"),
        "urdf", "elfin_s20_with_camera.urdf.xacro")
    # Same expansion the robot_description Command performs for RSP and
    # move_group (scene pose on the joint, gz hardware plugin, named pose).
    urdf_xml, _pose = expand_and_patch(
        xacro_path, config_path=scene_tf_config,
        xacro_args=[
            "use_gz_sim:=true",
            "hardware_plugin:=gz_ros2_control/GazeboSimSystem",
        ] + list(initial_joint_args))
    identity = build_identity(
        scene_tf_config=scene_tf_config,
        calibration_revision=cfg["frame_calibration_revision"],
        urdf_text=urdf_xml,
        srdf_text=_gazebo_semantic_description()["robot_description_semantic"],
        tool_link="suction_contact_frame",
        atlas_files=resolve_atlas_files(load_atlas_runtime_for_scene(
            scene_tf_config, str(cfg["atlas_runtime_config"] or "") or None)),
        endpoints=identity_endpoints(endpoint_registry(peers)))
    return {
        "frame_runtime": True,
        "frame_identity_json": json.dumps(identity, sort_keys=True),
        "frame_peers": ",".join(peers),
        "frame_scene_revision": identity["scene_revision"],
    }


def _placement_prior_actions(cfg, frame_scene_revision):
    """The read-only prior sidecar, explicitly opt-in.

    Same node set and parameters as placement_prior.launch.py; the
    frame revision comes from the running frame runtime so the prior
    joins the same scene identity Compute/Select use. OFF by default:
    no prior processes exist unless start_placement_prior:=true.
    """
    # NOTE: _bool_text returns a "true"/"false" STRING (always truthy) —
    # the original `not _bool_text(...)` guard could never return early,
    # so any frame_runtime:=false boot raised below. Truthiness must use
    # _as_bool; prior nodes were never started either way (IfCondition),
    # so this fix does not change behaviour for existing boots.
    if not _as_bool(cfg["start_placement_prior"]):
        return []
    import yaml as _yaml
    from ament_index_python.packages import (
        get_package_share_directory as _share)
    from luggage_description.scene_tf_config_utils import (
        load_scene_tf_config as _load_scene, origin_in_world as _origin)
    from luggage_description.scene_tf_publisher import (
        rpy_to_quaternion as _rpy_q)
    from luggage_description.xacro_robot_with_scene_base import (
        expand_and_patch as _expand)
    scene_path = str(cfg["scene_tf_config"])
    if not frame_scene_revision:
        raise RuntimeError(
            "start_placement_prior requires frame_runtime:=true (the "
            "sidecar joins the running scene identity)")
    share = _share("luggage_description")
    xml, _ = _expand(
        os.path.join(share, "urdf", "elfin_s20_with_camera.urdf.xacro"),
        config_path=scene_path, xacro_args=[])
    with open(os.path.join(share, "config", "S20_with_camera.srdf")) as fh:
        semantic = fh.read().replace(
            'name="elfin_s20_with_camera"', 'name="S20"', 1)
    with open(os.path.join(_share("elfin_moveit_config"),
                           "config", "kinematics.yaml")) as fh:
        kinematics = _yaml.safe_load(fh)
    translation, rpy = _origin(_load_scene(scene_path))
    model = {"robot_description": xml,
             "robot_description_semantic": semantic}
    common = {"use_sim_time": True}
    return [
        Node(package="luggage_planning",
             executable="grasp_local_check_node", name="grasp_local_check",
             output="screen",
             parameters=[model, common,
                         {"robot_description_kinematics": kinematics}]),
        Node(package="luggage_planning",
             executable="placement_tool_check_node",
             name="placement_tool_check", output="screen",
             parameters=[model, common]),
        Node(package="luggage_planning",
             executable="place_prior_node.py", name="place_prior",
             output="screen",
             parameters=[model, common, {
                 "frame_scene_revision": frame_scene_revision,
                 "evidence_dir": "",
                 "container_translation": [float(v) for v in translation],
                 "container_quaternion_xyzw": [
                     float(v) for v in _rpy_q(rpy)],
                 "collision_margin_m": 0.0,
             }]),
    ]


def _launch_setup(context):
    _check_renderer()
    cfg = _resolved_launch_config(context)
    scene_tf_config = cfg["scene_tf_config"]
    from luggage_gazebo.operation_launch import validate_operation_selection, operation_composition, server_render_engine, operation_perception_parameters
    render_engine = server_render_engine(cfg)
    complete_operation = validate_operation_selection(cfg)
    gui = _as_bool(cfg["gui"])
    initial_joint_args = _initial_joint_xacro_args(cfg)
    frame_params = _frame_runtime_params(cfg, scene_tf_config,
                                         initial_joint_args)
    operation_nodes, operation_runtime = [], {}
    if complete_operation:
        model_path = os.path.join(get_package_share_directory('luggage_description'),
                                  'urdf', 'elfin_s20_with_camera.urdf.xacro')
        robot_xml, _ = expand_and_patch(model_path, config_path=scene_tf_config,
            xacro_args=['use_gz_sim:=true', 'hardware_plugin:=gz_ros2_control/GazeboSimSystem']
                       + list(initial_joint_args))
        operation_nodes, operation_runtime = operation_composition(cfg, robot_xml,
            _gazebo_semantic_description()['robot_description_semantic'])
        frame_params = {'frame_scene_revision': operation_runtime['frame_scene_revision']}

    preload_world = LaunchConfiguration("preload_world", default="").perform(context)
    sequence = _csv_strings(cfg["sequence_ids"])
    if preload_world:
        from luggage_gazebo.preload import ARRIVALS, verify_preload_world
        verify_preload_world(preload_world, cfg)
        sequence = list(ARRIVALS)
    world_path = preload_world or cfg["world_sdf"] or os.path.join(
        get_package_share_directory("luggage_gazebo"), "worlds", "airport_loading.sdf"
    )
    if not os.path.isfile(world_path):
        raise ValueError(f"world_sdf does not exist: {world_path}")
    # Must start running (-r). gz_ros2_control SwitchController needs a
    # nonzero sim period; a paused world times out JSB/arm activation.
    # Moving-link gravity is off in the URDF so observe does not collapse
    # before the arm controller claims the joints.
    world_arg = shlex.quote(world_path) if preload_world else world_path
    gz_args = (("-r -v 3 " if gui else "-s -r -v 3 ") + world_arg
               + " --render-engine-server " + render_engine)

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py"
            )
        ),
        launch_arguments={"gz_args": gz_args, "on_exit_shutdown": "true"}.items(),
    )

    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="clock_bridge",
        output="screen",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
    )
    use_perception_cond = IfCondition(_bool_text(cfg["use_perception"]))

    # D435 + Mid-360S -> ROS names the rest of the stack consumes.
    # Keep both in this one process: eval graph_error treats >3
    # parameter_bridge PIDs as a leftover dual-sim.
    # gpu_lidar publishes LaserScan on /livox/scan and a dense virtual cloud on
    # /livox/scan/points; bridge it to /livox/sim_raw_points so
    # mid360_scan_pattern_node.py emits a non-repetitive Mid-360-rate cloud
    # (~18.4k pts/frame @ 10 Hz, full 0.50° x 0.46° frustum in 0.5 s) onto
    # /livox/lidar. No per-point times.
    camera_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="camera_bridge",
        output="screen",
        arguments=[
            "/d435/image@sensor_msgs/msg/Image[gz.msgs.Image",
            "/d435/depth_image@sensor_msgs/msg/Image[gz.msgs.Image",
            "/d435/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
            "/livox/scan/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked",
        ],
        remappings=[
            ("/d435/image", "/camera/color/image_raw"),
            ("/d435/depth_image", "/camera/depth/image_meters"),
            ("/d435/camera_info", "/camera/depth/camera_info"),
            ("/livox/scan/points", "/livox/sim_raw_points"),
        ],
        parameters=[{"use_sim_time": True}],
        condition=use_perception_cond,
    )

    depth_republisher = Node(
        package="luggage_gazebo",
        executable="depth_image_republisher.py",
        name="depth_image_republisher",
        output="screen",
        parameters=[{"use_sim_time": True, "near_depth_m": 0.26}],
        condition=use_perception_cond,
    )
    camera_info_alias = Node(
        package="luggage_gazebo",
        executable="camera_info_alias.py",
        name="camera_info_alias",
        output="screen",
        parameters=[{"use_sim_time": True}],
        condition=use_perception_cond,
    )
    mid360_scan_pattern = Node(
        package="luggage_gazebo",
        executable="mid360_scan_pattern_node.py",
        name="mid360_scan_pattern",
        output="screen",
        parameters=[{
            "use_sim_time": True,
            "input_topic": "/livox/sim_raw_points",
            "output_topic": "/livox/lidar",
            "cycle_frames": 5,
            "seed": 360,
        }],
        condition=use_perception_cond,
    )

    # PF-R10: per-thread glibc arenas ratcheted transient geometry
    # allocations into unbounded RSS (measured +359 MiB/43 s on the
    # detector during cargo processing; offline 16-thread repro 76.6 vs
    # 50.1 MiB with the cap). One arena pair per node bounds it. The
    _arena_env = {"MALLOC_ARENA_MAX": "2"}
    # Filter/detector variant: their per-frame geometry buffers are large
    # and transient, so pinning glibc's mmap threshold (which otherwise
    # ratchets toward the size of every freed block, up to 32 MiB) routes
    # them through mmap/munmap and returns pages on free. The segmenter
    # must NOT get this: its CLIP buffers would churn through page
    # faults per frame (measured no_top growth, reverted 2026-09-09).
    _arena_env_mmap = {
        "MALLOC_ARENA_MAX": "2",
        "MALLOC_MMAP_THRESHOLD_": "131072",
        "MALLOC_TRIM_THRESHOLD_": "262144",
    }

    preprocessor_config = os.path.join(
        get_package_share_directory("luggage_perception"),
        "config", "sensor_preprocessor.yaml",
    )
    preprocessor_overrides = [
        {"use_sim_time": True},
        # F02 observation admission rides the same scene revision the
        # runtime chain measured (no-op when frame_runtime is off).
        {"frame_scene_revision": frame_params.get("frame_scene_revision",
                                                  "")},
    ]

    # Persistent ROS exposure of the gz world services: runtime box spawn
    # (pickup_box_spawner) and the M4 vacuum kinematic follow (set_pose).
    service_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="world_service_bridge",
        output="screen",
        arguments=[
            "/world/%s/create@ros_gz_interfaces/srv/SpawnEntity" % WORLD_NAME,
            "/world/%s/remove@ros_gz_interfaces/srv/DeleteEntity" % WORLD_NAME,
            "/world/%s/set_pose@ros_gz_interfaces/srv/SetEntityPose" % WORLD_NAME,
        ],
    )

    scene_viz = Node(
        package="luggage_gazebo",
        executable="scene_viz_node.py",
        name="scene_viz",
        output="screen",
        parameters=[{
            "scene_tf_config": scene_tf_config,
            "use_sim_time": True,
        }],
    )
    box_spawner = Node(
        package="luggage_gazebo",
        executable="pickup_box_spawner_node.py",
        output="screen",
        # No use_sim_time: the spawner needs no clock, and a 1 kHz /clock
        # subscription burns CPU in every rclpy node that asks for it.
        parameters=[{
            "scene_tf_config": scene_tf_config,
            "visual_kind": cfg["visual_kind"],
            "size_mode": cfg["size_mode"],
            "box_catalog_config": cfg["box_catalog_config"],
            "visual_settle_sec": 2.0,
            "render_asset_root": os.path.join(cfg["operation_run_dir"],"render_assets") if complete_operation else "",
            "rigid_carry_attachment": complete_operation,
            "attachment_evidence_dir": os.path.join(cfg["operation_run_dir"], "physical_attachment") if complete_operation else "",
            "physics_robot_model": ET.fromstring(robot_xml).get('name') if complete_operation else "",
            "yaw_mode": cfg["yaw_mode"],
            "yaw_range": _csv_floats(cfg["yaw_range"], (0.0, 0.0)),
            "xy_jitter_range": _csv_floats(
                cfg["xy_jitter_range"], (0.0, 0.0)),
            "sequence_ids": sequence,
            "random_seed": int(float(cfg["random_seed"])),
        }],
    )

    use_semantic = _as_bool(cfg["use_semantic"])

    detector_parameters = [{
        "scene_tf_config": scene_tf_config,
        "use_semantic": use_semantic,
        "top_surface_mode": cfg["top_surface_mode"],
        "publish_suction_top_domain": complete_operation,
        "pickup_mode": cfg["pickup_mode"],
        # Eval fixture only (privilege boundary exception 5): the detector
        # emits the spawner's declared size; off on the online path.
        "eval_declared_size": _as_bool(cfg["eval_declared_size"]),
        **operation_perception_parameters(cfg),
        **pickup_parameters(launch_pickup(cfg, environment="sim")),
        "use_sim_time": True,
        "depth_topic": "/luggage/preprocessed/camera/depth/image",
        # The semantic chain (preprocessor 4-6 Hz + YOLO + point filter)
        # adds ~0.3-1.0 s of latency on top of the raw path the 1.0 s
        # default was sized for; measured stale ages peaked ~1.9 s.
        "cloud_max_age_sec": 2.5,
        "estimate_retry_count": 4,
        "estimate_retry_period_sec": 0.25,
        # Platform-free height (E3): measured support only; no
        # configured platform Z (omitted is valid configuration).
        "support_mode": "auto",
        "platform_z": "",
        # SuitcaseViewWait kept but unused (0 = skip).
        "suitcase_update_timeout_sec": 0.0,
    }]

    # Semantic chain (Todo 1): preprocessed RGB -> label mask -> cargo cloud.
    # Default off so the accepted raw-depth path stays the daily launch; the
    # eval driver turns it on explicitly (require_backend guards stub runs).
    semantic_config = os.path.join(
        get_package_share_directory("luggage_perception"),
        "config", "semantic_segmenter.yaml")
    require_backend = cfg["semantic_require_backend"]
    # [ST09-I S5.7-6] assets come from the INSTALL overlay via the
    # package share (colcon-installed vendor + checkpoint; hash-recorded
    # in the acceptance manifest). No main-workspace path, no source
    # tree, no user cache, no bare filename (whose ultralytics fallback
    # is a network download) — an absent asset is a NAMED launch error.
    clip_vendor_dir, semantic_model_path = _semantic_asset_paths(cfg)
    if use_semantic:
        _require_semantic_assets(clip_vendor_dir, semantic_model_path)
    segmenter_env = dict(_arena_env)
    segmenter_env["YOLO_AUTOUPDATE"] = "false"
    segmenter_env["LUGGAGE_CLIP_VENDOR_DIR"] = clip_vendor_dir
    if use_semantic:
        # [ST09-I S5.7-6] frozen python deps, segmenter-scoped: prefix
        # first on ITS paths, user site disabled, cuda libs reachable.
        # Scoped on purpose — the rest of the stack must keep resolving
        # numpy/cv2 from the overlay/system (compiled ROS extensions).
        pydeps, nvidia_libs = _semantic_pydeps_env(cfg)
        segmenter_env["PYTHONNOUSERSITE"] = "1"
        segmenter_env["PYTHONPATH"] = [
            pydeps, os.pathsep,
            EnvironmentVariable("PYTHONPATH", default_value=""),
        ]
        if nvidia_libs:
            segmenter_env["LD_LIBRARY_PATH"] = [
                os.pathsep.join(nvidia_libs), os.pathsep,
                EnvironmentVariable("LD_LIBRARY_PATH", default_value=""),
            ]
    point_filter_overrides = {
        "use_sim_time": True,
        "publish_untracked_cargo": True,
        "untracked_include_obstacle": True,
    }

    if _as_bool(cfg["pickup_in_process"]):
        if not use_semantic or not _as_bool(cfg["use_perception"]):
            raise ValueError("pickup_in_process requires perception and semantic inputs")
        # Simulation readiness, frozen input capture and RGB-D mapping have
        # independent DDS readers. The four pickup stages never read these mirrors.
        camera_nodes = []
        local_capture = os.environ.get("ELFIN_LOCAL_PICKUP_CAPTURE")
        if local_capture and cfg["pickup_mode"] == "event":
            detector_parameters = [*detector_parameters, {"pickup_evidence_dir": local_capture}]
        pickup_nodes = [Node(
            package="luggage_perception", executable="pickup_pipeline_node.py",
            output="screen", arguments=["--mirror"],
            additional_env={**segmenter_env, "OPENBLAS_NUM_THREADS": "1"},
            parameters=[
                # Humble groups parameters by node selector in first-seen order.
                # Load both named YAMLs before any wildcard overrides from this unnamed action.
                preprocessor_config, semantic_config,
                *preprocessor_overrides, point_filter_overrides,
                segmenter_parameters(scene_tf_config, semantic_model_path,
                                     require_backend, cfg["pickup_mode"]),
                *detector_parameters,
            ],
        )]
    else:
        preprocessor = Node(
            package="luggage_perception",
            executable="sensor_preprocessor_node.py",
            name="sensor_preprocessor",
            output="screen",
            condition=use_perception_cond,
            additional_env=_arena_env,
            parameters=[preprocessor_config, *preprocessor_overrides],
        )
        detector = Node(
            package="luggage_perception",
            executable="luggage_detector_node.py",
            output="screen",
            # Place-only / planning-only stacks start with use_perception:=false
            # so acceptance can assert perception nodes are absent.
            condition=IfCondition(_bool_text(cfg["use_perception"])),
            # OPENBLAS 1: the support transform is a small-matrix matmul; the
            # full-core BLAS spin both burns CPU and fans allocations across
            # the OpenBLAS pool's threads.
            additional_env={**_arena_env_mmap, "OPENBLAS_NUM_THREADS": "1"},
            parameters=detector_parameters,
        )
        segmenter = simulation_segmenter_node(
            scene_config=scene_tf_config,
            semantic_config=semantic_config,
            pickup_mode=cfg["pickup_mode"],
            model_path=semantic_model_path,
            require_backend=require_backend,
            environment=segmenter_env,
            condition=IfCondition(_bool_text(cfg["use_semantic"])),
        )
        point_filter = Node(
            package="luggage_perception",
            executable="semantic_point_filter_node.py",
            name="semantic_point_filter",
            output="screen",
            additional_env={**_arena_env_mmap, "OPENBLAS_NUM_THREADS": "1"},
            condition=IfCondition(_bool_text(cfg["use_semantic"])),
            parameters=[semantic_config, point_filter_overrides],
        )
        camera_nodes = [preprocessor]
        pickup_nodes = [detector, segmenter, point_filter]

    jsb_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "60",
            "--switch-timeout",
            "30",
        ],
        output="screen",
    )
    arm_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "elfin_arm_controller",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "60",
            "--switch-timeout",
            "30",
        ],
        output="screen",
    )
    # Pick/retreat shells (Todo 3). Default off so perception-only
    # debugging is unaffected; the closed-loop eval turns them on.
    poses_path = cfg["robot_poses_config"]
    motion_chain = [
        Node(
            package="luggage_planning",
            executable="scene_manager_node.py",
            name="scene_manager",
            output="screen",
            parameters=[{
                "use_sim_time": True,
                "scene_tf_config": scene_tf_config,
                "world_frame": "world",
                "pickup_object_id": "pickup_box",
                **frame_params,
            }],
            condition=IfCondition(_bool_text(cfg["use_motion"])),
        ),
        Node(
            package="luggage_planning",
            executable="motion_planner_node.py",
            name="motion_planner",
            output="screen",
            remappings=action_remappings(EXECUTE)
            if _as_bool(cfg["diagnostic_capture"]) else [],
            parameters=[{
                "use_sim_time": True,
                "scene_tf_config": scene_tf_config,
                "robot_poses_config": poses_path,
                "named_pose_duration": float(cfg["named_pose_duration"]),
                "named_pose_max_vel": float(cfg["named_pose_max_vel"]),
                "velocity_scaling": float(cfg["velocity_scaling"]),
                "acceleration_scaling": float(cfg["acceleration_scaling"]),
                "enable_legacy_interfaces": False,
                **frame_params,
            }, {"atlas_enabled": False}, operation_runtime],
            condition=IfCondition(_bool_text(cfg["use_motion"])),
        ),
    ]

    observe_hold = Node(
        package="luggage_gazebo",
        executable="observe_pose_hold.py",
        name="observe_pose_hold",
        condition=IfCondition(_bool_text(not complete_operation)),
        output="screen",
        parameters=[{
            "spawn_at_observe": (
                _as_bool(cfg["spawn_at_observe"])
            ),
            "robot_poses_config": cfg["robot_poses_config"],
            "observe_pose_name": cfg["observe_pose_name"],
        }],
    )

    robot_description = _robot_description_param(scene_tf_config, initial_joint_args)
    if complete_operation:
        robot_description = {'robot_description': ParameterValue(robot_xml, value_type=str)}
    move_group = _move_group_node(robot_description, cfg["use_moveit"],
                                  _as_bool(cfg["diagnostic_capture"]))
    # Same URDF/SRDF move_group plans with. Pick certification calls
    # /validate_route_v2; without this node the first authorized detect
    # dies as BUILD_FAILED / CERT_SERVICE_UNAVAILABLE.
    motion_chain.extend(operation_nodes)
    motion_chain.append(Node(
        package="luggage_planning",
        executable="validate_route_node",
        name="validate_route_v2",
        output="screen",
        parameters=[
            robot_description,
            _gazebo_semantic_description(),
            {"use_sim_time": True},
        ],
        condition=IfCondition(_bool_text(cfg["use_motion"])),
    ))

    # Top-down orthographic RViz view (same viewpoint as the camera) plus
    # RobotModel/TF/point cloud/image panels for calibration checks.
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", os.path.join(
            get_package_share_directory("luggage_gazebo"), "rviz", "sim_full.rviz")],
        condition=IfCondition(_bool_text(cfg["use_rviz"])),
    )

    controller_actions=[jsb_spawner,
        RegisterEventHandler(OnProcessExit(target_action=jsb_spawner,on_exit=[arm_spawner])),
        RegisterEventHandler(OnProcessExit(target_action=arm_spawner,on_exit=[observe_hold,move_group]))]
    if complete_operation:
        from luggage_gazebo.controller_startup import bounded_controller_startup
        controller_actions=bounded_controller_startup([observe_hold,move_group])

    return [
        gz_sim,
        clock_bridge,
        camera_bridge,
        depth_republisher,
        camera_info_alias,
        mid360_scan_pattern,
        *camera_nodes,
        service_bridge,
        box_spawner,
        scene_viz,
        *pickup_nodes,
        *motion_chain,
        Node(
            package="luggage_planning",
            executable="vacuum_controller_node.py",
            name="vacuum_controller",
            output="screen",
            parameters=[{"use_sim_time": True, "attachment_geometry_config": str(cfg["attachment_geometry_config"]),
                         "physical_release_on_detach": complete_operation,
                         "rigid_physics_attachment": complete_operation,
                         "observer_payload_mask_barrier": complete_operation,
                         "enable_legacy_interfaces": False, **frame_params}],
            condition=IfCondition(_bool_text(cfg["use_vacuum"])),
        ),
        *_robot_state_publisher_actions(
            scene_tf_config, robot_description,
            frame_scene_revision=frame_params.get("frame_scene_revision",
                                                  "")),
        *_placement_prior_actions(
            cfg, frame_params.get("frame_scene_revision", "")),
        *_spawn_scene_and_robot(
            scene_tf_config, initial_joint_args,
            watchdog_sec=float(cfg["startup_watchdog_sec"]),
            container_in_world=bool(preload_world),
        ),
        *controller_actions,
        rviz,
    ]


def generate_launch_description():
    def profile_arg(name, description=""):
        return DeclareLaunchArgument(
            name,
            default_value=_PROFILE_SENTINEL,
            description=(
                (description + " ") if description else ""
            ) + "Default is taken from profile_config, then built-in fallback.",
        )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "profile_config",
                default_value=os.path.join(get_package_share_directory('luggage_gazebo'),
                                           'config', 'joint_operation.profile.yaml'),
                description="Optional grouped YAML profile. CLI launch args override profile values.",
            ),
            profile_arg('pickup_mode', 'continuous, request or event'),
            profile_arg('pickup_in_process', 'Share pickup inputs and mirror capture topics'),
            profile_arg('planning_pipeline', 'joint_operation only; segmented packing is retired.'),
            profile_arg('operation_lidar_topic', 'Physical-frame PointCloud2 topic for the single O owner.'),
            profile_arg('operation_lidar_frame', 'Expected physical LiDAR acquisition frame.'),
            profile_arg('operation_lidar_structure_calibration_file', 'Measured empty-structure calibration JSON; empty retains all hits.'),
            profile_arg('operation_lidar_structure_sensor_mount_id', 'Reviewed mount/calibration identity matching that file.'),
            profile_arg('operation_lidar_max_joint_velocity_rad_s', 'Maximum admitted measured joint speed in rad/s.'),
            profile_arg('operation_lidar_local_surface', 'Attenuate LiDAR misses surrounded by same-layer hits.'),
            profile_arg('operation_lidar_ray_policy', 'LiDAR ray updates, recorded or bounded_surface.'),
            profile_arg('operation_lidar_require_settled', 'Gate lidar O input on a settled arm; false admits every fresh scan (raster scans need no settling).'),
            profile_arg('operation_payload_mask_padding_m', 'Metres past the carried safety envelope deleted from lidar before OCC. Robot self-mask padding is separate.'),
            profile_arg('occupancy_backend', 'Complete-operation map owner: observer or grid_g; exactly one starts.'),
            profile_arg('operation_o_sources', 'Measured inputs for selected map: rgbd, lidar (OCC only) or rgbd_lidar; grasp RGB-D stays present.'),
            profile_arg('operation_run_dir', 'Absolute fresh evidence/journal directory for joint_operation.'),
            profile_arg('eval_declared_size', 'Eval fixture only: perception emits the spawner declared size instead of the measured one; requires the eval driver, never a perception result.'),
            profile_arg('operation_candidate_limit', 'Distinct placement-position budget (1..32); normal default 8.'),
            profile_arg('operation_path_cache_scope', 'Successful-path proposals: shared, run_local (fresh run only), disabled.'),
            profile_arg('operation_placement_policy', 'Placement preference: legacy or priority.'),
            profile_arg('operation_position_ranker', 'Position ordering: native, learned or hybrid.'),
            profile_arg('operation_policy_weights', 'Absolute model.safetensors path for learned or hybrid ordering.'),
            profile_arg('operation_pipeline_mode', 'Repeated-work mode: reference, deduplicated, prefetched.'),
            profile_arg('operation_cpp_decision', 'Use the measured C++ draft in simulation.'),
            profile_arg('operation_search_mode', 'Search organization: legacy, shared, joint, batched or canonical.'),
            profile_arg('operation_settled_geometry_policy_file', 'Shared explicit engineering spatial-error policy; canonical mode only.'),
            profile_arg('operation_settled_geometry_calibration_file', 'Legacy calibrated spatial-error evidence; mutually exclusive with policy.'),
            profile_arg('operation_vertical_policy_file', 'C++ decision policy YAML. Empty selects builtin_adaptive for C++ only.'),
            profile_arg('operation_search_allowed_orientations', 'Comma-separated supported horizontal subset: wdh,dwh.'),
            profile_arg('operation_search_session_max_bytes', 'Request result storage limit; resource exhaustion never means infeasible.'),
            profile_arg('operation_max_native_candidates', 'Bound placement/contact native budget (1..64); normal default 16.'),
            profile_arg('operation_prepare_budget_s', 'Diagnostic complete-preparation watchdog, not a production latency target.'),
            profile_arg('operation_execution_budget_s', 'Complete execution/observation watchdog; includes retained trajectory time and certification.'),
            profile_arg('operation_connection_max_edge_s', 'Maximum native connection search time per edge.'),
            profile_arg('operation_connection_backend', 'Experimental native backend; legacy remains default.'),
            profile_arg('operation_connection_interface', 'Versioned connector contract: v2 or explicit-session v3.'),
            profile_arg('operation_connection_random_seed', 'Positive frozen process seed; zero only preserves uncontrolled legacy.'),
            profile_arg('operation_connection_direct_check', 'Independent checked straight-line proposal before search.'),
            profile_arg('operation_connection_reuse_graph', 'V3 LazyPRM compact checked-path graph reuse; never execution authority.'),
            profile_arg('operation_connection_routing', 'ordered or aperture_mixture; mixture permits multiple observed crossings.'),
            profile_arg('operation_connection_guide_repair_enabled', 'Existing bounded OCC guide/prefix repair; freeze equally for comparisons.'),
            profile_arg('operation_placement_batch_size', 'Pinned placement batch size within unchanged total candidate and time caps.'),
            profile_arg('operation_atlas_prefer_branch_quality', 'Retired. Only false is accepted.'),
            profile_arg('operation_atlas_mode', 'Retired. Only disabled is accepted.'),
            profile_arg('operation_max_branch_attempts', 'Complete-operation branch attempts within the shared deadline.'),
            profile_arg('operation_max_branch_attempts_per_candidate', 'Branch attempts per coupled grasp and placement candidate.'),
            profile_arg('operation_max_contact_proposals_per_direction', 'Observed contact proposals per directed heading, 1..4; a search bound, not an error tolerance.'),
            profile_arg('operation_source_refresh_attempts', 'Bounded full suffix recertifications after an unsubmitted source-change refusal (1..8).'),
            profile_arg('trajectory_postprocess_backend', 'Experimental carry postprocess: off, ompl_totg, drake, trajopt; independently certified.'),
            profile_arg('observation_postprocess_backend', 'Experimental post-place view postprocess: off, ompl_totg, drake, trajopt; bounded per box.'),
            profile_arg('operation_post_place_completion_policy', 'Post-place observation requires top_fresh.'),
            profile_arg('operation_post_place_views', 'Maximum additional measured post-place camera views (0 disables, 1..3).'),
            profile_arg('operation_depth_pixel_stride', 'Measured depth pixel sampling stride for the joint O owner.'),
            profile_arg('operation_depth_max_rate_hz', 'Most admitted depth O updates per second on the acquisition clock; 0 keeps every settled frame.'),
            profile_arg('volume_evidence_source', 'Legacy placement volume reader; complete operation uses occupancy_backend.'),
            profile_arg('cargo_map_max_raycast_points', 'Legacy G integration ray budget.'),
            profile_arg(
                "scene_tf_config",
                "Scene TF YAML path.",
            ),
            profile_arg("world_sdf", "Optional airport_loading world SDF fixture."),
            DeclareLaunchArgument("preload_world", default_value="",
                                  description="Isolated G1 SDF created by simulation.py"),
            profile_arg(
                "use_moveit",
                "Start move_group after the arm controller (needed for IK / pose targets).",
            ),
            profile_arg("pickup_policy", "dynamic, strict or explicit g10/g4. No hardware calibration."),
            profile_arg("suction_contact_model_config", "Contact device YAML. Defaults to installed model."),
            profile_arg("preview_suction_file", "Required only for explicit g10/g4 pickup."),
            profile_arg("pickup_peak", "G10/G4 override with unit, e.g. 6mm or record."),
            profile_arg("pickup_contact_hash", "Optional expected effective pickup SHA-256."),
            profile_arg("top_surface_mode", "Detector top surface mode: legacy or dynamic measured suction candidates."),
            profile_arg("diagnostic_capture", "Opt-in diagnostic action/service boundary routing; requires capture node."),
            profile_arg("joint_capture_mode", "Joint-command boundary capture: off | armed | window (requires instrumented gz_ros2_control overlay)."),
            profile_arg("joint_capture_run_dir", "Fresh run directory for joint-command capture streams."),
            profile_arg("gui", "Start Gazebo GUI."),
            profile_arg("server_render_engine", "Gazebo sensor renderer: ogre or ogre2; recorded in the resolved profile."),
            profile_arg(
                "start_placement_prior",
                "Read-only placement-prior sidecar (explicit opt-in; "
                "default false = zero prior processes)."),
            profile_arg(
                "startup_watchdog_sec",
                "Seconds to wait for /controller_manager after the S20 create "
                "before aborting the launch; 0 disables the gate.",
            ),
            profile_arg("use_rviz", "Start RViz."),
            profile_arg(
                "use_cargo_map",
                "Start cargo_volume_mapper (geometry-commit "
                "occupancy grid + surface_2d)."),
            profile_arg(
                "require_confirmed_map",
                "A placed box leaves the cargo map pending until an "
                "integrated view confirms it (two-box rehearsal profile)."),
            profile_arg(
                "use_packing",
                "Start placement_planner (ComputePlacement with "
                "aperture + corridor gates)."),
            profile_arg(
                "use_vacuum",
                "Start vacuum_controller (sim backend: gz "
                "kinematic follow + PlanningScene attach)."),
            profile_arg(
                "use_motion",
                "Start waypoint_generator + motion_planner "
                "(pick/retreat shells; move_group must also be "
                "on via use_moveit)."),
            profile_arg(
                "named_pose_duration",
                "Max GoToRobotPose FJT duration in seconds "
                "(was 8; actual time is min of this and "
                "max joint delta / named_pose_max_vel).",
            ),
            profile_arg(
                "named_pose_max_vel",
                "GoToRobotPose nominal joint speed in rad/s "
                "(joint_limits max is 1.57).",
            ),
            profile_arg(
                "velocity_scaling",
                "Motion planning trajectory velocity scaling factor "
                "(default 0.3).",
            ),
            profile_arg(
                "acceleration_scaling",
                "Motion planning trajectory acceleration scaling factor "
                "(default 0.3).",
            ),
            profile_arg(
                "use_semantic",
                "Start the YOLO semantic chain (segmenter + point "
                "filter) and feed the detector the cargo cloud."),
            profile_arg(
                "use_perception",
                "Start the perception stack (preprocessor, camera "
                "bridge, depth republisher, detector). Place-only eval "
                "profiles set false so perception nodes are absent."),
            profile_arg(
                "hull_margin",
                "Placement planner inward hull clearance in metres "
                "(default 0 = flush-wall, historical behavior)."),
            profile_arg(
                "structural_search",
                "G3 structural-first placement chain (session batches "
                "+ snug ranking, same hard gates; default false keeps "
                "the legacy exhaustive chain)."),
            profile_arg(
                "structural_budget_s",
                "Structural search session budget in seconds "
                "(default 20)."),
            profile_arg(
                "min_support_ratio",
                "Placement planner stacking support ratio "
                "(default 0.6)."),
            profile_arg(
                "last_result_max_candidates",
                "Candidates kept in the placement last_result dump "
                "(default 24)."),
            profile_arg(
                "semantic_require_backend",
                "If set, segmenter startup fails unless "
                "stats['backend'] starts with this prefix "
                "(e.g. bbox_fill). Empty disables the guard."),
            profile_arg(
                "semantic_model_name",
                "YOLO-World checkpoint for the segmenter. Empty (the "
                "default) resolves the colcon-installed copy under the "
                "luggage_perception package share; an explicit path "
                "overrides. A bare filename must never be used: it "
                "resolves against the launch CWD and falls back to a "
                "network download."),
            profile_arg(
                "semantic_clip_vendor_dir",
                "Offline CLIP vendor dir (clip_pkg/ + deps/ + "
                "clip_models/) exported to the segmenter as "
                "LUGGAGE_CLIP_VENDOR_DIR. Empty (the default) resolves "
                "the colcon-installed copy under the "
                "luggage_perception package share."),
            profile_arg(
                "semantic_pydeps_dir",
                "Frozen python deps prefix for the segmenter (torch/"
                "ultralytics/cuda). Empty (the default) resolves "
                "<candidate ws>/third_party/python/pydeps-frozen, deployed by scripts/"
                "dependencies/deploy_python_deps.sh; the user site is never "
                "an allowed source. Missing prefix = named launch "
                "failure when use_semantic is on.",
            ),
            profile_arg(
                "visual_kind",
                "Pickup visual: box (primitive AABB) or mesh "
                "(pre-scaled suitcase STL, visual=collision)."),
            profile_arg(
                "size_mode",
                "Pickup size: catalog (small/medium/large) or "
                "continuous (box visual only)."),
            profile_arg(
                "box_catalog_config",
                "Optional spawn-only box catalog path; empty uses the installed catalog. "
                "Perception and planning still use measured geometry."),
            profile_arg(
                "yaw_mode",
                "Override catalog yaw_mode (discrete/continuous)."),
            profile_arg(
                "yaw_range",
                "Yaw range used when yaw_mode is continuous."),
            profile_arg(
                "xy_jitter_range",
                "Pickup XY jitter half-widths in metres."),
            profile_arg(
                "sequence_ids",
                "Comma-separated catalog ids for SpawnNextBox "
                "(e.g. carryon,standard). Empty = weighted random."),
            profile_arg(
                "random_seed",
                "Pickup spawner RNG seed (-1 = entropy). Fixed seeds "
                "make catalog mass sampling deterministic."),
            profile_arg(
                "spawn_at_observe",
                "Spawn gz_ros2_control at the named observe pose.",
            ),
            profile_arg(
                "observe_pose_name",
                "Key in robot_poses YAML (observe or pickup_observe).",
            ),
            profile_arg(
                "robot_poses_config",
                "Robot named-pose YAML path.",
            ),
            profile_arg(
                "atlas_runtime_config",
                "Retired. Keep empty.",
            ),
            profile_arg(
                "atlas_enabled",
                "Retired. Only false is accepted.",
            ),
            profile_arg(
                "box_count",
                "Route budget scale: 60 s times this box count "
                "(1 box 60 s, 3 boxes 180 s).",
            ),
            profile_arg("cargo_map_resolution_m",
                        "Shared OCC/surface grid metres; empty uses cargo_grid.yaml."),
            profile_arg("attachment_geometry_config",
                        "Attachment-owned diagnostic geometry policy YAML."),
            profile_arg(
                "frame_runtime",
                "Start the typed v2 runtime chain (identity heartbeats + "
                "readiness gating; requires the full stack on).",
            ),
            profile_arg(
                "frame_calibration_revision",
                "Calibration identity label stamped into the runtime "
                "identity.",
            ),
            profile_arg(
                "frame_driver_peer",
                "Driver node name that joins the v2 graph as the client "
                "peer.",
            ),
            SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", _resource_path()),
            SetEnvironmentVariable("IGN_GAZEBO_RESOURCE_PATH", _resource_path()),
            OpaqueFunction(function=_joint_capture_env),
            OpaqueFunction(function=_launch_setup),
        ]
    )
