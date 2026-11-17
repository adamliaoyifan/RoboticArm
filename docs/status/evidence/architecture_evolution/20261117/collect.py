#!/usr/bin/env python3
"""Read-only frozen-source probes. Outputs evidence, never mutates source."""
import hashlib
import json
import pathlib
import subprocess

ROOT = pathlib.Path(__file__).resolve().parents[5]
OUT = pathlib.Path(__file__).resolve().parent
BASE = json.loads((OUT / "baseline.json").read_text())["head"]
SNAPSHOT = pathlib.Path(json.loads((OUT / "snapshot_location.json").read_text())["path"])
COMMANDS = []


def run(name, args, cwd=ROOT):
    result = subprocess.run(args, cwd=cwd, capture_output=True)
    target = OUT / "probes" / (name + ".txt")
    target.parent.mkdir(exist_ok=True)
    target.write_bytes(result.stdout)
    stderr = target.with_suffix(".stderr")
    stderr.write_bytes(result.stderr)
    COMMANDS.append(dict(id=name, argv=args, cwd=str(cwd), exit_code=result.returncode,
                         stdout=str(target.relative_to(ROOT)),
                         stderr=str(stderr.relative_to(ROOT)),
                         sha256=hashlib.sha256(result.stdout).hexdigest()))
    return result.stdout.decode()


PATHS = [
    "src/luggage_planning/luggage_planning/contracts/orchestration_contracts.py",
    "src/luggage_planning/luggage_planning/contracts/exploration_contracts.py",
    "src/luggage_planning/luggage_planning/routing/retreat_continuation.py",
    "src/luggage_planning/luggage_planning/routing/corridor_supergraph.py",
    "src/luggage_planning/luggage_planning/routing/factory.py",
    "src/luggage_planning/luggage_planning/place/place_service.py",
    "src/luggage_planning/luggage_planning/capture/ik_diagnostics.py",
    "src/luggage_planning/luggage_planning/adapters/frame_message_adapters.py",
    "src/luggage_planning/luggage_planning/joint_operation/aperture_tool_geometry.py",
    "src/luggage_planning/luggage_planning/joint_operation/aperture.py",
    "src/luggage_planning/luggage_planning/atlas/layout.py",
    "src/luggage_planning/luggage_planning/attachment/payload_geometry.py",
    "src/luggage_description/luggage_description/payload_geometry.py",
    "src/luggage_description/luggage_description/scene_tf_config_utils.py",
    "src/luggage_planning/scripts/trajectory_selector_node.py",
    "src/luggage_planning/scripts/motion_planner_node.py",
    "src/luggage_planning/scripts/hardware_pick_driver.py",
    "src/luggage_planning/CMakeLists.txt", "src/luggage_msgs/CMakeLists.txt",
    "src/luggage_perception/CMakeLists.txt", "src/luggage_gazebo/CMakeLists.txt",
    "src/luggage_packing/luggage_packing/packing_replay.py",
    "src/luggage_packing/luggage_packing/value_estimator.py",
    "src/luggage_perception/luggage_perception/robot_self_point_filter.py",
    "src/luggage_perception/scripts/cargo_volume_mapper_node.py",
    "src/luggage_perception/scripts/perception_preprocessor_node.py",
    "docs/architecture/production_orchestration.md", "docs/architecture/placement.md",
    "docs/architecture/placement_prior.md", "docs/architecture/cargo_grid.md",
    "docs/architecture/sensor_data_pipeline.md", "docs/architecture/frame_contracts.md",
    "docs/architecture/motion_compensation.md", "docs/architecture/privilege_boundary.md",
    "docs/architecture/README.md", "docs/CONTEXT.md",
]

SYMBOLS = [
    "refine_retreat", "fixed_tool_vertices", "_copy_segments", "_build_motion_messages",
    "handle_build_v2", "format_event", "luggage_planning.adapters.frame_message_adapters",
    "luggage_planning.atlas.layout", "corridor_supergraph", "value_estimator",
    "build_production_route_producer", "allow_latest_tf_fallback", "container_inner_dimensions",
    "orchestration_contracts", "exploration_contracts", "compatibility_v1",
    "robot_self_point_filter", "BuildMotionSequence", "SelectPlacePath",
]


def main():
    sources = []
    for i, path in enumerate(PATHS):
        text = run(f"source-{i:02d}", ["git", "show", f"{BASE}:{path}"])
        sources.append(dict(path=path, probe=f"source-{i:02d}", sha256=hashlib.sha256(text.encode()).hexdigest()))
        run(f"history-{i:02d}", ["git", "log", "--follow", "-12", "--format=%H %aI %s", BASE, "--", path])
    references = {}
    files = [p for p in SNAPSHOT.rglob("*") if p.is_file()]
    for symbol in SYMBOLS:
        matches = []
        for path in files:
            if path.suffix not in {".py", ".txt", ".yaml", ".xml", ".action", ".srv", ".msg", ".sh", ".json"}:
                continue
            for no, line in enumerate(path.read_text(errors="replace").splitlines(), 1):
                if symbol in line:
                    rel = path.relative_to(SNAPSHOT).as_posix()
                    group = "test" if "/test/" in rel or "/tests/" in rel else "source_or_tool"
                    matches.append(dict(path=rel, line=no, text=line.strip(), group=group))
        references[symbol] = matches
    (OUT / "source_index.json").write_text(json.dumps(sources, indent=2) + "\n")
    (OUT / "references.json").write_text(json.dumps(references, ensure_ascii=False, indent=2) + "\n")
    (OUT / "commands.json").write_text(json.dumps(COMMANDS, indent=2) + "\n")
    print(json.dumps(dict(sources=len(sources), commands=len(COMMANDS), failed=[x["id"] for x in COMMANDS if x["exit_code"]]), indent=2))


if __name__ == "__main__":
    main()
