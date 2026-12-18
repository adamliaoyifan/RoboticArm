"""Reconcile action, independent joint feedback and acknowledged Newton steps."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
import yaml


RELEASE = "ccb210944d58e02b5c21e0f40495553494888bc79d49e93bad18a9716e6d2f17"


def load(path):
    return json.loads(path.read_bytes())


def require(ok, check):
    if not ok:
        raise ValueError(check)


def audit(folder, limits, poses):
    graph = load(folder / "graph.json")
    require(graph["controllers"] == {"joint_state_broadcaster": "active",
                                     "elfin_arm_controller": "active"} and graph["clocks"] == 1,
            "controller discovery")
    m = load(folder / "manifest.json")
    hello = load(folder / "hello.json")
    capture = load(folder / "fjt.json")
    samples = capture["samples"]
    events = capture["events"]
    rows = [json.loads(line) for line in (folder / "steps.jsonl").read_text().splitlines()]
    period = m["dt_ms"] * 1000000
    every = 10000000 // period
    require(m["teardown_exit_code"] == 0 and not m["residuals_after"], "unclean exit")
    require(hello["solver"] == "SolverKamino" and not m["dirty"], "world identity")
    require(m["domain"] == 88 and m["stage"] in ("08b", "08c") and m["engine"] == "newton"
            and m["pid"] == hello["bridge"] and m["revision"] == load(folder.parent/"manifest.json")["commit"]
            and m["release"] == hello["release"] == RELEASE, "world receipt")
    require(len(samples) > 1 and rows, "no independent feedback")
    require(period == (10000000 if folder.name == "arm10" else 5000000), "wrong step")
    for i, r in enumerate(rows, 1):
        require(r["seq"] == i and r["epoch"] == hello["epoch"] and r["sim_ns"] == i * period,
                f"wrong session or timestamp at {i}")
        require(("target" in r) == (i > 1 and (i-1) % every == 0), f"wrong command phase at {i}")
    for i, sample in enumerate(samples):
        stamp = sample["t"]
        require(stamp > 0 and stamp % 10000000 == 0 and
                (not i or stamp - samples[i-1]["t"] == 10000000), "missing joint tick")
        src = rows[stamp // period - 1]
        require(all(src[k] == sample[k] for k in ("q", "dq")), f"feedback mismatch at {stamp}")
    if folder.name == "disconnect":
        failure = load(folder / "failure.json")
        require(events[0]["pid"] == int((folder / "manager.pid").read_text()) and
                max(map(abs, events[0]["actual"]["dq"])) > .1 and
                failure["epoch"] == hello["epoch"] and failure["pending"] is None, "wrong fault")
        require(m["exit_code"] != 0 and len(events) == 1 and events[0]["fault"] == "manager"
                and len(rows) < m["steps"] and failure["acknowledged"] == len(rows)
                and failure["error"] in ("ConnectionError", "ConnectionResetError","BrokenPipeError"),
                "missing motion disconnect evidence")
        return dict(steps=len(rows), failure=failure, last_sample_ns=samples[-1]["t"])
    require(m["outcome"] == "ARM_SESSION_COMPLETE" and len(rows) == m["steps"], "incomplete")
    require([e["status"] for e in events] == [4, 4, 5] and
            all(e["code"] == 0 for e in events[:2]), "FJT verdict")
    require([e["target"] for e in events] == [poses[1], poses[0], poses[1]], "wrong route")
    by_time = {s["t"]: s for s in samples}
    require(all(e["actual"] == by_time.get(e["actual"]["t"]) for e in events), "unobserved endpoint")
    require(events[0]["actual"]["t"] < events[1]["actual"]["t"] < events[2]["actual"]["t"],
            "event order")
    require(max(map(abs, events[2]["actual"]["dq"])) > .1, "cancel outside motion")
    q = np.array([s["q"] for s in rows])
    v = np.array([s["dq"] for s in rows])
    dt = period / 1e9
    a = np.diff(v, axis=0) / dt
    jerk = np.diff(a, axis=0) / dt
    require(np.isfinite(q).all() and np.isfinite(v).all(), "nonfinite joints")
    endpoint = max(np.abs(np.subtract(e["actual"]["q"], e["target"])).max() for e in events[:2])
    end = events[1]["actual"]["t"] // period
    target = np.array([r["target"] for r in rows[:end] if "target" in r])
    tracking = np.abs(q[every*2-1:end:every] - target).max()
    require(endpoint < .01 and np.max(np.abs(v[-int(1/dt):])) == 0 and
            np.max(np.abs(q[-1] - events[-1]["target"])) > .01, "did not reach or hold")
    verdict = dict(steps=len(rows), joint_samples=len(samples), commands=len(rows)//every-1,
                   max_endpoint_rad=endpoint, max_tracking_rad=tracking, peak_rad_s=np.abs(v).max(),
                   peak_rad_s2=np.abs(a).max(), peak_rad_s3=np.abs(jerk).max(),
                   final_hold_rad=np.max(np.abs(q[-1]-events[-1]["actual"]["q"])),
                   repeat_cancel=events[-1].get("duplicate_cancel_code"))
    cut = events[-1]["actual"]["t"] // period - 1
    verdict["post_cancel_max_rad"] = np.max(np.abs(q[cut:]-q[cut]))
    verdict["last_motion_ms"] = int(np.flatnonzero(v[cut:].any(axis=1))[-1]) * m["dt_ms"]
    if "received_ns" in samples[0]:
        ages = [(s["received_ns"]-rows[s["t"]//period-1]["received_ns"])/1e6 for s in samples]
        verdict["feedback_age_ms_median_p95_max"] = np.percentile(ages,[50,95,100]).tolist()
    verdict["within_limits"] = all(np.abs(v[:,i]).max() <= axis["max_velocity"] and
                                   np.abs(a[:,i]).max() <= axis["max_acceleration"]
                                   for i, axis in enumerate(limits))
    return verdict


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("assets", type=Path)
    args = parser.parse_args()
    root = Path.cwd()
    config = root / "src/elfin_moveit_config/config/joint_limits.yaml"
    n02 = args.assets
    release = (n02 / "release.json").read_bytes()
    require(hashlib.sha256(release).hexdigest() == RELEASE, "unapproved static release")
    fk = (n02 / "fk/report.json").read_bytes()
    require(hashlib.sha256(fk).hexdigest() == json.loads(release)["evidence_sha256"]["fk/report.json"],
            "unapproved FK")
    pose_data = json.loads(fk)["validation"]["poses"]
    poses = [pose_data[k]["values"] for k in ("pickup_observe_sim", "portal_observe_sim")]
    axes = yaml.safe_load(config.read_bytes())["joint_limits"]
    results = {k: audit(args.root/k, [axes[f"elfin_joint{i}"] for i in range(1,7)], poses)
               for k in ("arm5","arm10","disconnect") if (args.root/k).is_dir()}
    print(json.dumps(results, indent=2))
    require(set(results) == {"arm5","arm10","disconnect"} and
            all(results[k]["within_limits"] and results[k]["repeat_cancel"] == 3
                for k in ("arm5","arm10")), "missing fault or invalid motion")
