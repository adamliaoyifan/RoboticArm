#!/usr/bin/env python3
"""Additional selected primary records; keep the first discovery probes intact."""
import json
import pathlib
from collect import ROOT, OUT, BASE, SNAPSHOT, COMMANDS, run

EXTRA_PATHS = [
    "src/luggage_planning/luggage_planning/planning_contract/attachment_geometry.py",
    "src/luggage_description/luggage_description/payload_geometry/attachment_geometry.py",
    "src/luggage_perception/scripts/sensor_preprocessor_node.py",
    "src/luggage_planning/scripts/waypoint_generator_node.py",
    "src/luggage_planning/config/python_module_layout.json",
    "scripts/production/module_layout.py", "scripts/production/check_install.py",
    "scripts/production/README.md", "scripts/occ_compat/oracle.py",
    "src/luggage_perception/scripts/observer_depth_node.py",
    "src/luggage_perception/src/observer_self_mask_node.cpp",
    "src/luggage_perception/scripts/ros1_reference/world_scene_mapper_node.py",
    "src/luggage_description/config/scene_tf_deploy_update.yaml",
    "src/luggage_description/config/scene_tf.yaml.example",
    "src/luggage_description/config/scene_tf_deploy.yaml",
    "src/luggage_planning/luggage_planning/standalone/select.py",
    "src/luggage_planning/luggage_planning/joint_operation/prepare_node.py",
    "src/luggage_planning/launch/hardware_packing.launch.py",
    "src/luggage_planning/launch/planning_diagnostics.launch.py",
    "src/luggage_planning/test/test_st09_typed_build.py",
    "src/luggage_planning/test/test_retreat_continuation.py",
    "src/luggage_planning/test/test_frame_migration_messages.py",
    "src/luggage_planning/test/test_layout_atlas.py",
    "src/luggage_planning/test/test_ik_diagnostics.py",
    "src/luggage_perception/luggage_perception/eval/pf_a1_static_audit.py",
    "src/luggage_perception/test/eval/test_pf_a1_static_audit.py",
    "src/luggage_planning/test/test_frame_migration_placement.py",
]
DIFFS = [
    "e40df9801d", "713cfbb6", "7af40220c9", "7bd6ac8e50", "4f8801bb07",
    "904a6de24b", "9e45b00aaf", "07beb458e3", "17859a7286", "437d9eaaac",
    "a7a475510d", "999892720f", "2df8ddce18", "7c1d2b2c7f", "e314cca014",
    "6c0cd41d35", "911e03d4f6", "51c2a5e09a", "ea19c48c6f", "ba3a1cde79",
    "27248965e9", "b96a0d230b", "299bd2b67a", "cffc2c23f5", "eab69ea0c4",
    "493a454c65", "341f0cc3c3", "8507ccaea9",
]


def main():
    for i, path in enumerate(EXTRA_PATHS):
        run(f"extra-source-{i:02d}", ["git", "show", f"{BASE}:{path}"])
        run(f"extra-history-{i:02d}", ["git", "log", "--follow", "-8", "--format=%H %aI %s", BASE, "--", path])
    for rev in DIFFS:
        run("diff-" + rev, ["git", "show", "--format=fuller", "--find-renames", rev, "--", "src", "scripts", "docs/architecture", ".cursor/rules"])
    for i, symbol in enumerate(["_copy_segments", "_build_motion_messages", "fixed_tool_vertices", "allow_latest_tf_fallback", "schema_version", "self_mask"]):
        run(f"pickaxe-{i}", ["git", "log", "--format=%H %aI %s", BASE, "-S", symbol, "--", "src", "scripts/occ_compat"])
    groups = {
        "module-boundaries": r"aperture_tool_geometry|retreat_continuation|ik_diagnostics|atlas.layout|frame_message_adapters|corridor_supergraph|python_module_layout",
        "legacy-entry": r"enable_legacy_interfaces|compatibility.v1|handle_build_v2|BuildMotionSequence|SelectPlacePath",
        "old-self-filter": r"RobotSelfPointFilter|robot_self_point_filter|allow_latest_tf_fallback|observer_self_mask",
        "prototypes": r"orchestration_contracts|exploration_contracts|PlanNextCargoView|OperatorPrompt|LoadTaskStatus|EvaluateCargoViews|OrchestratorStep",
        "height-boundaries": r"container_inner_dimensions|ceiling_z_container|LEGACY v3 payload shim",
        "research-semantics": r"value_estimator|value_hat|_copy_segments|_build_motion_messages|format_event|refine_retreat|fixed_tool_vertices",
    }
    for name, pattern in groups.items():
        run("refs-" + name, ["rg", "-n", pattern, "src", "scripts", "--glob", "*.py", "--glob", "*.cpp", "--glob", "*.hpp", "--glob", "*.txt", "--glob", "*.json", "--glob", "*.yaml"], SNAPSHOT)
    run("worktree-overlay", ["git", "diff", BASE, "--", "src/luggage_msgs", "src/luggage_description", "src/luggage_planning/luggage_planning/contracts", "src/luggage_perception/luggage_perception/eval/pf_a1_static_audit.py", "src/luggage_perception/test/eval/test_pf_a1_static_audit.py", "docs/status/reviews/CALL_ROUTE_RETIREMENT_20261116.md"])
    (OUT / "supplement_commands.json").write_text(json.dumps(COMMANDS, indent=2) + "\n")
    print(json.dumps(dict(commands=len(COMMANDS), nonzero=[x["id"] for x in COMMANDS if x["exit_code"]]), indent=2))


if __name__ == "__main__":
    main()
