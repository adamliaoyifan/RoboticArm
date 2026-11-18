"""Consolidate terminal observed files; never infer physical fullness or reachability."""
import hashlib
import json
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
OUT = Path(__file__).resolve().parent


def read(relative):
    return json.loads((ROOT / relative).read_text())


cases = []
for seed in range(3):
    base = f"claude_g8/capacity-{seed}"
    observed = read(f"root_g8_analysis/seed{seed}/summary.json")
    driver = read(f"{base}/driver/manifest.json")
    timing = read(f"claude_g8/timing-capacity-{seed}.json")
    motion = read(f"root_g8_analysis/seed{seed}/motion.json")
    topics = observed["failure_window"]["topics"].values()
    native_carry_connections = []
    for index, prep in enumerate(timing["preparation"], 1):
        if not prep.get("request_id"):
            native_carry_connections.append(dict(
                box=index, verdict="not_evaluated",
                reason="timing preparation response lacks request_id; no inferred native join"))
            continue
        prefix = prep["request_id"] + ":"
        rows = [row for row in timing["native_boundaries"]
                if row.get("kind") == "connection"
                and row.get("request_id", "").startswith(prefix)
                and ":carry:" in row["request_id"]]
        native_carry_connections.append(dict(
            box=index, calls=len(rows),
            reasons=dict(Counter(row.get("reason") for row in rows)),
            summed_service_elapsed_s=sum(row.get("elapsed_s", 0) for row in rows),
            scope="nested service times, not physical controller executions",
        ))
    cases.append(dict(
        seed=seed,
        completed_boxes=observed["completed_boxes"],
        spawned_boxes=observed["spawned_boxes"],
        product_outcome=observed["outcome"],
        stop_classification=observed["stop_classification"],
        stages=driver["stages"],
        preparation=observed["boxes"],
        native_carry_connections=native_carry_connections,
        floor_footprint_fraction=observed["floor_footprint_fraction"],
        first_planned_stack=observed["first_planned_stack"],
        floor_pair_gaps=observed["floor_pair_gaps"],
        support=observed["support"],
        run_host=timing["run_host"],
        timing_coverage=timing["coverage"],
        carry=[{key: row[key] for key in (
            "box", "planned_duration_s", "actual_host_s", "observed_joint_rtf",
            "joint_travel_rad", "planned_duration_at_observed_rtf_host_s")}
            for row in motion["motions"] if row["role"] == "carry"],
        capture_complete=observed["capture_complete"],
        missing=observed["missing"],
        reference_audit=observed["reference_audit"],
        failure_window_verdict=observed["failure_window"]["verdict"],
        minimum_pre_failure_s=min(t["pre_failure_lower_bound_s"] for t in topics),
        minimum_post_failure_s=min(t["post_failure_lower_bound_s"] for t in topics),
        maximum_required_window_gap_s=max(t["maximum_window_gap_s"] for t in topics),
    ))

inputs = [f"claude_g8/{name}" for name in ("campaign.json", "owner_result.json")]
for seed in range(3):
    inputs += [f"claude_g8/capacity-{seed}/manifest.json",
               f"claude_g8/capacity-{seed}/driver/manifest.json",
               f"claude_g8/timing-capacity-{seed}.json",
               f"root_g8_analysis/seed{seed}/summary.json",
               f"root_g8_analysis/seed{seed}/motion.json"]
result = dict(
    schema="final-qualification-observed-integration-v1",
    frozen_revision="485db91c",
    scoped_three_box=dict(verdict="PASS", completed=3, new_runs=0,
                          evidence_reused=True, source="claude_g6/three-box/manifest.json"),
    mixed_campaign_owner=read("claude_g8/owner_result.json"),
    cases=cases,
    scene_copy_profile=read("root_g8_analysis/scene_copy_profile/summary.json"),
    final_frozen_identity=read("root_g8_analysis/final_frozen_identity.json"),
    input_hashes={name: hashlib.sha256((ROOT / name).read_bytes()).hexdigest() for name in inputs},
    script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
    not_evaluated=[
        "Physical maximum or packing-policy improvement; search stopped before cap30.",
        "Population startup/execution reliability; finite cases only.",
        "Native optimizer build/solve/simplification internal phases absent from telemetry.",
        "Historical transport-service failure below the preserved client boundary.",
        "Global27 frame migration, G/Livox/Atlas and physical hardware motion outside scope.",
    ],
)
(OUT / "integration.json").write_text(json.dumps(result, indent=2) + "\n")
for c in cases:
    print(json.dumps({k: c[k] for k in ("seed", "completed_boxes", "stop_classification",
          "floor_footprint_fraction", "minimum_pre_failure_s", "minimum_post_failure_s",
          "maximum_required_window_gap_s", "run_host", "carry")}))
