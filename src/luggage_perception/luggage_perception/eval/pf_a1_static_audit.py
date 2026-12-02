#!/usr/bin/env python3
"""PF-A1 static privileged-input audit. No ROS.

Scans direct GetCurrentBox type imports/references in Humble geometry nodes.
This is a source inventory, not a transitive data-flow or runtime isolation
proof. Epoch-parser behavior is tested independently of helper names.
"""

from __future__ import division

import ast
import os

# Online Humble nodes that estimate or consume pickup geometry.
ONLINE_GEOMETRY_NODES = (
    "src/luggage_perception/scripts/luggage_detector_node.py",
    "src/luggage_perception/scripts/semantic_segmenter_node.py",
    "src/luggage_perception/scripts/semantic_point_filter_node.py",
    "src/luggage_perception/scripts/sensor_preprocessor_node.py",
    "src/luggage_perception/scripts/cargo_volume_mapper_node.py",
    "src/luggage_planning/scripts/waypoint_generator_node.py",
    "src/luggage_packing/scripts/placement_planner_node.py",
)

# Sim attach backend: privileged box pose/size is expected here, not in
# the height estimator. Classified separately; does not fail PF-A1 height.
SIM_BACKEND_NODES = (
    "src/luggage_planning/scripts/vacuum_controller_node.py",
)

EVAL_PROVIDERS = (
    "src/luggage_gazebo/scripts/pickup_box_spawner_node.py",
    "scripts/platform_free_height_gate4_eval.py",
    "src/luggage_gazebo/scripts/pack_eval_driver.py",
    "src/luggage_gazebo/scripts/place_smoke_driver.py",
    "src/luggage_gazebo/scripts/pick_retreat_eval_driver.py",
    "src/luggage_perception/luggage_perception/eval/gate4_scoring.py",
    "src/luggage_perception/luggage_perception/eval/detection_gate_sampling.py",
    "src/luggage_perception/luggage_perception/eval/detection_accuracy.py",
)

CLASS_SENSOR = "sensor_observation"
CLASS_CONFIG = "calibrated_deployment_config"
CLASS_TASK = "backend_neutral_task_lifecycle"
CLASS_PRIVILEGED = "privileged_simulation_truth"
CLASS_EVAL = "eval_only_reference"
CLASS_SIM_BACKEND = "sim_backend_only"


def _read(root, rel):
    path = os.path.join(root, rel)
    with open(path, "r") as handle:
        return handle.read()


def _online_getcurrentbox_lines(text):
    """Find actual interface imports/accesses, including import aliases.

    GetCurrentBox is an active wire type; no implementation helper name is
    required or forbidden. Comments, docstrings and unrelated identifiers do
    not establish a dependency. Dynamic imports/data flow are outside scope.
    """
    tree = ast.parse(text)
    imports = {}
    hits = set()
    target = "luggage_msgs.srv.GetCurrentBox"
    for node in ast.walk(tree):
        if isinstance(node, ast.ImportFrom) and node.module:
            for alias in node.names:
                qualified = node.module + "." + alias.name
                imports[alias.asname or alias.name] = qualified
                if qualified == target:
                    hits.add(alias.lineno)
        elif isinstance(node, ast.Import):
            for alias in node.names:
                imports[alias.asname or alias.name.split(".")[0]] = (
                    alias.name if alias.asname else alias.name.split(".")[0])

    def qualified_name(node):
        if isinstance(node, ast.Name):
            return imports.get(node.id, "")
        if isinstance(node, ast.Attribute):
            parent = qualified_name(node.value)
            return parent + "." + node.attr if parent else ""
        return ""

    for node in ast.walk(tree):
        if isinstance(node, (ast.Name, ast.Attribute)) and qualified_name(node) == target:
            hits.add(node.lineno)
    return sorted(hits)


def audit_tree(root):
    """Return direct-interface inventory and its limited source verdict."""
    findings = []
    blockers = []

    for rel in ONLINE_GEOMETRY_NODES:
        text = _read(root, rel)
        gc_lines = _online_getcurrentbox_lines(text)
        if gc_lines:
            blockers.append({
                "id": "online_getcurrentbox",
                "file": rel,
                "lines": gc_lines,
                "detail": "GetCurrentBox import or client in online geometry node",
            })
        findings.append({
            "file": rel,
            "layer": "online_geometry",
            "getcurrentbox_lines": gc_lines,
        })

    vacuum_text = _read(root, SIM_BACKEND_NODES[0])
    vacuum_gc = _online_getcurrentbox_lines(vacuum_text)

    eval_hits = []
    for rel in EVAL_PROVIDERS:
        if not os.path.isfile(os.path.join(root, rel)):
            continue
        text = _read(root, rel)
        eval_hits.append({
            "file": rel,
            "getcurrentbox_lines": _online_getcurrentbox_lines(text),
        })

    inventory = _inventory_table(vacuum_gc)

    height_pass = not blockers
    return {
        "schema_version": 2,
        "scope": "direct GetCurrentBox imports/references only; not runtime data-flow certification",
        "height_geometry_pass": height_pass,
        "blockers": blockers,
        "online_geometry_nodes": findings,
        "sim_backend": {
            "file": SIM_BACKEND_NODES[0],
            "getcurrentbox_lines": vacuum_gc,
            "class": CLASS_SIM_BACKEND,
            "hardware_provider": (
                "hardware DO0/DO1 + DI0; no simulated pose/size/mass provider"),
        },
        "eval_providers": eval_hits,
        "inventory": inventory,
    }


def _inventory_table(vacuum_gc_lines):
    """Source-to-consumer table required by PF-A1."""
    return [
        {
            "input": "/luggage/preprocessed/camera/color+depth images",
            "class": CLASS_SENSOR,
            "sim_provider": "Gazebo rgbd_camera via ros_gz_bridge + preprocessor",
            "hardware_provider": "D435 (or equivalent) driver + preprocessor",
            "consumers": "semantic_segmenter, semantic_point_filter, luggage_detector",
            "feeds_online_geometry": True,
            "privileged": False,
        },
        {
            "input": "/joint_states",
            "class": CLASS_SENSOR,
            "sim_provider": "gz_ros2_control / observe_pose_hold",
            "hardware_provider": "elfin hardware joint state",
            "consumers": "sensor_preprocessor motion gate",
            "feeds_online_geometry": False,
            "privileged": False,
        },
        {
            "input": "/tf and /tf_static at acquisition stamp",
            "class": CLASS_SENSOR,
            "sim_provider": "robot_state_publisher + scene_tf_publisher",
            "hardware_provider": "same publishers with measured scene_tf.yaml",
            "consumers": "detector, semantic_point_filter (stamped lookup)",
            "feeds_online_geometry": True,
            "privileged": False,
            "residual": (
                "semantic_segmenter self-body mask still uses latest TF "
                "(rclpy.time.Time()); PF-R3 cargo/filter path is stamped"),
        },
        {
            "input": "scene_tf pickup_source XY / container dims",
            "class": CLASS_CONFIG,
            "sim_provider": "scene_tf_deploy_update.yaml",
            "hardware_provider": "measured scene_tf.yaml via scene_hardware.launch",
            "consumers": "detector workspace XY, placement/scene_manager container",
            "feeds_online_geometry": False,
            "privileged": False,
            "note": "pickup_source.z is not passed into the height pipeline",
        },
        {
            "input": "platform_z node parameter",
            "class": CLASS_CONFIG,
            "sim_provider": "omitted in sim_world.launch (support_mode=auto)",
            "hardware_provider": "optional measured prior; configured mode only",
            "consumers": "PlatformFreeDetector compose_box_geometry",
            "feeds_online_geometry": False,
            "privileged": False,
        },
        {
            "input": "/luggage/current_box id+generation",
            "class": CLASS_TASK,
            "sim_provider": "pickup_box_spawner_node",
            "hardware_provider": (
                "omit topic (generation=0) or orchestrator JSON without pose"),
            "consumers": "detector, semantic_segmenter, semantic_point_filter",
            "feeds_online_geometry": False,
            "privileged": False,
        },
        {
            "input": "GetCurrentBox physical pose/size/mass",
            "class": CLASS_PRIVILEGED,
            "sim_provider": "pickup_box_spawner_node service, simulation physics only",
            "hardware_provider": "none (must not be required)",
            "consumers": (
                "vacuum_controller VacuumGate/SimVacuumBackend only; "
                "MoveIt attachment uses measured geometry"),
            "feeds_online_geometry": False,
            "privileged": True,
            "severity": "hardware_attach_followup",
            "getcurrentbox_lines": vacuum_gc_lines,
        },
        {
            "input": "GetCurrentBox / spawned model pose",
            "class": CLASS_EVAL,
            "sim_provider": "pickup_box_spawner_node service + gz spawn",
            "hardware_provider": "n/a (eval-only)",
            "consumers": "gate4_eval, pack/place/pick_retreat eval drivers",
            "feeds_online_geometry": False,
            "privileged": True,
            "getcurrentbox_in_vacuum": vacuum_gc_lines,
        },
        {
            "input": "box catalog sizes",
            "class": CLASS_CONFIG,
            "sim_provider": "box catalog YAML",
            "hardware_provider": "same catalog as deployment prior",
            "consumers": "pickup_box_spawner_node spawn only",
            "feeds_online_geometry": False,
            "privileged": False,
            "note": "catalog WDH must not enter DetectLuggage or ComputePlacement",
        },
        {
            "input": "Gazebo /world/*/set_pose",
            "class": CLASS_SIM_BACKEND,
            "sim_provider": "ros_gz_interfaces SetEntityPose",
            "hardware_provider": "none; hardware uses IO confirmation",
            "consumers": "vacuum_controller SimVacuumBackend",
            "feeds_online_geometry": False,
            "privileged": True,
            "severity": "sim_physics_follow",
        },
    ]


def write_report(report, path):
    import json
    directory = os.path.dirname(path)
    if directory:
        os.makedirs(directory, exist_ok=True)
    with open(path, "w") as handle:
        json.dump(report, handle, indent=2, sort_keys=True)
        handle.write("\n")
    return path
