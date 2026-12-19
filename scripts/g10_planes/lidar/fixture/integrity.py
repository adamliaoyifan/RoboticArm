import argparse
import csv
import hashlib
import json
import os
from pathlib import Path

import numpy as np


def records(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def get_truth(folder):
    surfaces = {}
    for r in records(folder / "truth.csv"):
        corners = np.array(
            [[float(r[f"c{i}_{axis}_mm"]) for axis in "xyz"] for i in range(1, 5)]
        )
        uncertainty = float(r["measurement_uncertainty_mm"])
        if (
            not np.isfinite(corners).all()
            or not 0 < uncertainty < 5
            or not r["instrument"].strip()
        ):
            raise ValueError("missing instrument or excessive uncertainty")
        centre = corners.mean(0)
        _, sig, v = np.linalg.svd(corners - centre, full_matrices=False)
        normal = v[-1] * np.sign(v[-1, 2])
        if (
            sig[1] < 1
            or normal[2] <= 0
            or np.max(abs((corners - centre) @ normal)) > uncertainty
        ):
            raise ValueError("degenerate or nonplanar fixture")
        if r["object"] in surfaces:
            raise ValueError("duplicate surface")
        surfaces[r["object"]] = (centre, normal, corners)
    if set(surfaces) != {"step", "plate"}:
        raise ValueError("missing truth surfaces")
    p, n, _ = surfaces["plate"]
    heights = (surfaces["step"][2] - p) @ n
    if np.any((heights < 20) | (heights > 30)):
        raise ValueError("step height out of band")
    return n.tolist(), heights.tolist()


def check_ptp(folder, begin, end):
    samples = records(folder / "ptp.csv")
    if not samples or any(
        r["locked"] != "1" or not r["source"].strip() for r in samples
    ):
        raise ValueError("missing or unlocked LiDAR PTP samples")
    t = np.array([int(r["stamp_ns"]) for r in samples], dtype=np.int64)
    offsets = np.array([int(r["lidar_minus_host_ns"]) for r in samples])
    if (
        (t < 0).any()
        or t[0] > begin
        or t[-1] < end
        or not np.all((np.diff(t) > 0) & (np.diff(t) <= 2_000_000_000))
    ):
        raise ValueError("PTP interval does not cover all windows or gaps >2s")
    return np.percentile(abs(offsets), [50, 95, 100]).tolist()


def check_windows(folder, joints, scans):
    windows = records(folder / "windows.csv")
    expected = [(p, s) for p in ("plate", "step", "removed") for s in ("slow", "fast")]
    if [(r["phase"], r["speed"]) for r in windows] != expected:
        raise ValueError("six phase and speed intervals required")
    report = []
    prev = -1
    for r in windows:
        a, b = int(r["lower_ns"]), int(r["upper_ns"])
        k = (scans[:, 0] >= a) & (scans[:, 1] < b)
        if a < prev or b <= a or k.sum() < 3:
            raise ValueError("overlap, reversed or <3 complete scans")
        prev = b
        first = np.searchsorted(joints, a, side="right") - 1
        last = np.searchsorted(joints, b)
        if first < 0 or last >= len(joints):
            raise ValueError("unbracketed window")
        dt = np.diff(joints[first : last + 1])
        if dt.min() <= 0 or dt.max() > 60_000_000:
            raise ValueError("invalid joint bracket")
        report.append(dict(**r, frames=int(k.sum()), max_gap_ms=dt.max() / 1e6))
    return report, min(int(r["lower_ns"]) for r in windows), prev


def validate_layout(msg):
    fields = {f.name: (f.offset, f.datatype, f.count) for f in msg.fields}
    required = {
        "x": (0, 7, 1),
        "y": (4, 7, 1),
        "z": (8, 7, 1),
        "line": (17, 2, 1),
        "timestamp": (18, 8, 1),
    }
    if (
        msg.header.frame_id != "livox_frame"
        or msg.is_bigendian
        or msg.height != 1
        or msg.width < 1
        or msg.point_step != 26
        or msg.row_step != msg.width * 26
        or len(msg.data) != msg.row_step
        or not required.items() <= fields.items()
    ):
        raise ValueError("unexpected Livox layout")


def main(folder, bag, out):
    from bagread import read, stamp

    out.mkdir(exist_ok=False)
    os.environ["BAG"] = str(bag)
    files = sorted(bag.glob("*.mcap")) + [bag / "metadata.yaml"]
    if len(files) < 2:
        raise ValueError("MCAP missing")
    with (out / "SHA256SUMS").open("w") as log:
        for p in files + sorted(folder.glob("*.csv")):
            h = hashlib.sha256()
            with p.open("rb") as fp:
                for block in iter(lambda: fp.read(1024 * 1024), b""):
                    h.update(block)
            print(h.hexdigest(), str(p.resolve()), sep="  ", file=log)
    joint = []
    scans = []
    count = {}
    topics = [
        "/joint_states",
        "/livox/lidar",
        "/tf_static",
        "/tf",
        "/robot_description",
        "/luggage/observation/lidar_points",
    ]
    for topic, msg in read(topics):
        count[topic] = count.get(topic, 0) + 1
        if topic == "/joint_states":
            if (
                msg.name != ["elfin_joint" + str(i + 1) for i in range(6)]
                or len(msg.position) != 6
                or not np.isfinite(msg.position).all()
            ):
                raise ValueError("invalid joint data")
            joint.append(stamp(msg))
        if topic == "/livox/lidar":
            validate_layout(msg)
            ns = np.ndarray(msg.width, "<f8", msg.data, offset=18, strides=(26,))
            if (
                not np.isfinite(ns).all()
                or abs(ns.min() - stamp(msg)) > 512
                or ns.max() - ns.min() > 130e6
            ):
                raise ValueError("invalid point stamps")
            scans.append((int(ns.min()), int(ns.max())))
    t = np.array(scans, dtype=np.int64)
    j = np.array(joint, dtype=np.int64)
    if len(t) < 2 or len(j) < 2:
        raise ValueError("insufficient timestamps")
    errors = []
    if set(count) != set(topics):
        errors.append("missing topics")
    if np.any(np.diff(j) <= 0) or np.any(np.diff(t[:, 0]) <= 0):
        errors.append("nonmonotonic timestamps")
    np.savetxt(
        out / "scans.csv",
        t,
        delimiter=",",
        fmt="%d",
        header="start_ns,end_ns",
        comments="",
    )
    result = {
        "count": count,
        "publish_hz": (len(t) - 1) * 1e9 / (t[-1, 0] - t[0, 0]),
        "joint_max_gap_ms": np.diff(j).max() / 1e6,
    }
    begin, end = t[0, 0], t[-1, 1]
    try:
        result["windows"], begin, end = check_windows(folder, j, t)
    except (ValueError, KeyError, FileNotFoundError) as e:
        errors.append("windows " + str(e))
    try:
        result["ptp_abs_ns"] = check_ptp(folder, begin, end)
    except (ValueError, KeyError, FileNotFoundError) as e:
        errors.append("ptp " + str(e))
    try:
        result["normal_and_step_mm"] = get_truth(folder)
    except (ValueError, KeyError, FileNotFoundError) as e:
        errors.append("truth " + str(e))
    result.update(
        errors=errors, input_integrity="fail" if errors else "pass", U1="not_evaluated"
    )
    (out / "result.json").write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result))
    return bool(errors)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    for name in ["folder", "bag", "out"]:
        p.add_argument(name, type=Path)
    a = p.parse_args()
    raise SystemExit(int(main(a.folder, a.bag, a.out)))
