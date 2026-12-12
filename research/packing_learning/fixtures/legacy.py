"""Inspect the frozen H run without importing a training repository or loading pickle."""

from hashlib import file_digest
from pathlib import Path

from packing_ml.contract import decode, read_file


PLAN_ID = "7f0ba2cf1498f4661472d834994610221c057a52721aa2d49657eea80ccb5a52"
FINAL_SHA256 = "3e5aec651f79c85137458b7a7c5fb279eac92999bb7f27c1938d71976729fa9d"


def verify_file(path: Path, expected: str) -> dict:
    with path.open("rb") as f:
        if file_digest(f, "sha256").hexdigest() != expected:
            raise ValueError(f"legacy checksum mismatch for {path}")
    return dict(path=str(path), sha256=expected)


def inspect_h(path: Path) -> dict:
    verify_file(path, "49e5518e41e2aab70a6f0a2af6b81dca02659f49286a995b75efaadc1208d485")
    plan = decode(read_file(path, 4 << 20))
    if plan["identity"] != PLAN_ID:
        raise ValueError("unexpected H plan")
    initial = plan["initial"]
    evidence = [verify_file(Path(initial["path"]), initial["sha256"]),
                verify_file(path.parent / "training/s7/cohort-0064.pt", FINAL_SHA256)]
    for filename, sha in plan["source"].items():
        if Path(filename).name in ("channel_space_observation.py", "channel_policy_model.py"):
            evidence.append(verify_file(Path(filename), sha))
    task = plan["task"]
    return dict(status="incompatible", plan=PLAN_ID, checked=evidence, loaded=False,
                queue_capacity=task["queue_capacity"], queue_rule=task["queue_rule"],
                size_m=task["size_m"], representation=plan["spatial_kind"],
                missing=["placed object centers, dimensions, yaw and mask",
                         "queue object features and action object indices",
                         "seven-channel heightmap in H training coordinates"])
