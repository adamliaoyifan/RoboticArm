"""Freeze and validate passive U1 inputs. No geometry is qualified here."""

import argparse
import csv
import hashlib
import json
import re
from collections import Counter
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from bagread import TOPICS, read, stamp

MAX_GAP_NS = 50_000_000
JOINTS = [f"elfin_joint{i}" for i in range(1, 7)]
WINDOWS = [(p, s) for p in ("plate", "step", "removed") for s in ("slow", "fast")]
POINT = np.dtype({
    "names": ["xyz", "line", "timestamp"],
    "formats": [("<f4", 3), "u1", "<f8"],
    "offsets": [0, 17, 18],
    "itemsize": 26,
})


class MissingCoverage(ValueError):
    """Incomplete windows block qualification without measuring a defect."""


def records(path):
    with path.open() as f:
        return list(csv.DictReader(f))


@dataclass
class Surface:
    centre: np.ndarray
    normal: np.ndarray
    corners: np.ndarray
    uncertainty: float

    def height(self, points):
        return (points - self.centre) @ self.normal

    def margins(self, points, normal):
        """Signed distances to the four projected edges, positive inside."""
        edges = np.roll(self.corners, -1, axis=0) - self.corners
        inward = np.cross(normal, edges)
        lengths = np.linalg.norm(inward, axis=1)
        if (lengths < 1).any():
            raise ValueError("degenerate fixture edge")
        inward /= lengths[:, None]
        signs = np.sign(np.sum((self.centre - self.corners) * inward, axis=1))
        if abs(signs.sum()) != 4:
            raise ValueError("unordered fixture corners")
        inward *= signs[:, None]
        return points @ inward.T - np.sum(self.corners * inward, axis=1)


def load_truth(folder):
    surfaces = {}
    for r in records(folder / "truth.csv"):
        corners = np.array(
            [[float(r[f"c{i}_{axis}_mm"]) for axis in "xyz"] for i in range(1, 5)]
        )
        uncertainty = float(r["measurement_uncertainty_mm"])
        if (not np.isfinite(corners).all() or not 0 < uncertainty < 5
                or not r["instrument"].strip()):
            raise ValueError("missing instrument or excessive uncertainty")
        centre = corners.mean(0)
        _, sig, v = np.linalg.svd(corners - centre, full_matrices=False)
        normal = v[-1] * np.sign(v[-1, 2])
        if (sig[1] < 1 or normal[2] <= 0
                or np.max(abs((corners - centre) @ normal)) > uncertainty):
            raise ValueError("degenerate or nonplanar fixture")
        if r["object"] in surfaces:
            raise ValueError("duplicate surface")
        surfaces[r["object"]] = Surface(centre, normal, corners, uncertainty)
    if set(surfaces) != {"step", "plate"}:
        raise ValueError("missing truth surfaces")
    plate, step = surfaces["plate"], surfaces["step"]
    for surface in (plate, step):
        if (surface.margins(surface.corners, plate.normal) < -1e-8).any():
            raise ValueError("nonconvex fixture")
    heights = plate.height(step.corners)
    if np.any((heights < 20 - 1e-8) | (heights > 30 + 1e-8)):
        raise ValueError("step height out of band")
    if (plate.margins(step.corners, plate.normal) < -1e-8).any() or step.normal @ plate.normal <= 0:
        raise ValueError("step outside plate or inverted")
    return plate, step


def get_truth(folder):
    plate, step = load_truth(folder)
    return plate.normal.tolist(), plate.height(step.corners).tolist()


def validate_limits(p95_ms, max_ms):
    if not 0 <= p95_ms <= max_ms or not np.isfinite(max_ms):
        raise ValueError("invalid PTP offset limits")


def check_ptp(folder, begin, end, p95_ms=1.0, max_ms=2.0, *, windows=()):
    validate_limits(p95_ms, max_ms)
    samples = records(folder / "ptp.csv")
    sources = {r["source"] for r in samples}
    if len(sources) != 1 or not re.fullmatch(
        r"livox_ptp:(?!.*d555)[A-Za-z0-9_-]+", next(iter(sources)), re.I
    ):
        raise ValueError("one device-specific Livox LiDAR PTP source required")
    if any(r["locked"] != "1" for r in samples):
        raise ValueError("unlocked LiDAR PTP")
    t = np.array([int(r["stamp_ns"]) for r in samples], dtype=np.int64)
    offsets = np.array([abs(int(r["lidar_minus_host_ns"])) for r in samples], dtype=np.int64)
    if (t[0] < 0 or t[0] > begin or t[-1] < end
            or not np.all((np.diff(t) > 0) & (np.diff(t) <= 2_000_000_000))):
        raise ValueError("PTP interval does not cover all windows or gaps >2s")

    def bounds(lower, upper):
        # Include both bracketing diagnostics even in short windows.
        left = np.searchsorted(t, lower, side="right") - 1
        right = np.searchsorted(t, upper) + 1
        stats = np.percentile(offsets[left:right], [50, 95, 100]).tolist()
        if stats[1] > p95_ms * 1e6 or stats[2] > max_ms * 1e6:
            raise ValueError(f"LiDAR PTP absolute offset exceeds limits at {lower}..{upper}")
        return stats

    for window in windows:
        window["ptp_abs_ns"] = bounds(int(window["lower_ns"]), int(window["upper_ns"]))
    return bounds(begin, end)


def check_windows(folder, joints, scans):
    windows = records(folder / "windows.csv")
    keys = [(r["phase"], r["speed"]) for r in windows]
    if keys != WINDOWS:
        if keys == [key for key in WINDOWS if key in keys]:
            raise MissingCoverage("missing phase or speed window")
        raise ValueError("six ordered phase and speed intervals required")
    if len(joints) < 2 or np.any(np.diff(joints) <= 0):
        raise ValueError("invalid joint timestamps")
    report = []
    prev = -1
    for r in windows:
        if not r["lower_ns"] or not r["upper_ns"]:
            raise MissingCoverage("missing window marks")
        a, b = int(r["lower_ns"]), int(r["upper_ns"])
        k = (scans[:, 0] >= a) & (scans[:, 1] < b)
        if a < prev or b <= a:
            raise ValueError("overlap or reversed window")
        prev = b
        first = np.searchsorted(joints, a, side="right") - 1
        last = np.searchsorted(joints, b)
        if first < 0 or last >= len(joints):
            raise ValueError("unbracketed window")
        dt = np.diff(joints[first:last + 1])
        if dt.max() > MAX_GAP_NS:
            raise ValueError("invalid joint bracket")
        if k.sum() < 3:
            raise MissingCoverage("fewer than 3 complete scans")
        report.append(dict(**r, frames=int(k.sum()), max_gap_ms=dt.max() / 1e6))
    return report, int(windows[0]["lower_ns"]), prev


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
        or len(fields) != len(msg.fields)
        or not required.items() <= fields.items()
    ):
        raise ValueError("unexpected Livox layout")


def check_epoch(header, received):
    if header < 10**18 or abs(header - received) > 2_000_000_000:
        raise ValueError("timestamp inconsistent with MCAP host epoch")


def points(msg, received):
    validate_layout(msg)
    check_epoch(stamp(msg), received)
    data = np.frombuffer(msg.data, dtype=POINT)
    ns = data["timestamp"]
    if (not np.isfinite(ns).all() or abs(int(ns.min()) - stamp(msg)) > 512
            or ns.max() - ns.min() > 130_000_000):
        raise ValueError("invalid point stamps or scan span")
    if not np.isfinite(data["xyz"]).all():
        raise ValueError("nonfinite Livox XYZ")
    return data


def publishers(folder):
    identities = {}
    for topic in ("robot_description", "joint_states"):
        for when in ("before", "after"):
            text = (folder / f"{topic}.{when}.txt").read_text()
            block, separator, _ = text.partition("Subscription count:")
            fields = {}
            for line in block.splitlines():
                key, _, value = line.partition(": ")
                fields.setdefault(key, []).append(value)
            name = fields.get("Node name", [])
            namespace = fields.get("Node namespace", [])
            gid = fields.get("GID", [])
            if (not separator or fields.get("Publisher count") != ["1"]
                    or fields.get("Endpoint type") != ["PUBLISHER"]
                    or fields.get("Topic type") != [TOPICS["/" + topic]]
                    or len(name) != 1 or not name[0].strip()
                    or len(namespace) != 1 or not namespace[0].startswith("/")
                    or (topic == "robot_description" and name != ["robot_state_publisher"])
                    or len(gid) != 1 or not re.fullmatch(r"(?:[0-9a-f]{2}\.){23}[0-9a-f]{2}", gid[0])
                    or not int(gid[0].replace(".", ""), 16)):
                raise ValueError(f"missing or duplicate publisher identity for /{topic}")
            identity = dict(node=name[0], namespace=namespace[0], gid=gid[0])
            if identities.setdefault(topic, identity) != identity:
                raise ValueError(f"changed publisher for /{topic}")
    return identities


def sha256(path):
    h = hashlib.sha256()
    with path.open("rb") as fp:
        for block in iter(lambda: fp.read(1024 * 1024), b""):
            h.update(block)
    return h.hexdigest()


def evidence(folder, bag):
    """Exact inventory, including any separately archived calibration assets."""
    paths = set(folder.iterdir()) | set(bag.iterdir())
    paths.update((folder / "calibration").rglob("*"))
    for path in sorted(paths):
        if path.is_symlink() or any(c in str(path) for c in "\r\n\\"):
            raise ValueError(f"unsupported evidence path {path}")
        if path.is_file():
            yield path
        elif not path.is_dir():
            raise ValueError(f"expected regular evidence file {path}")


def verify_freeze(folder, bag, out):
    manifest = out / "SHA256SUMS"
    expected = {}
    for line in manifest.read_text().splitlines():
        digest, name = line.split("  ", 1)
        if name in expected or not re.fullmatch("[a-f0-9]{64}", digest):
            raise ValueError("invalid SHA256SUMS entry")
        expected[name] = digest
    files = [*evidence(folder, bag), out / "result.json"]
    if set(expected) != {str(p) for p in files}:
        raise ValueError("SHA256SUMS inventory mismatch")
    for path in files:
        if sha256(path) != expected[str(path)]:
            raise ValueError(f"SHA256SUMS mismatch for {path}")
    return sha256(manifest)


@dataclass
class Capture:
    times: np.ndarray
    positions: np.ndarray
    scans: np.ndarray
    description: str
    static: list
    dynamic: set
    report: dict


def inspect_capture(folder, bag, limits):
    validate_limits(**limits)
    joint, positions, scans, static = [], [], [], []
    dynamic = set()
    description = ""
    count = Counter()
    for topic, msg, received in read(bag):
        count[topic] += 1
        if topic == "/joint_states":
            if (msg.name != JOINTS or len(msg.position) != 6
                    or not np.isfinite(msg.position).all()):
                raise ValueError("invalid joint data")
            check_epoch(stamp(msg), received)
            joint.append(stamp(msg))
            positions.append(msg.position)
        elif topic == "/livox/lidar":
            ns = points(msg, received)["timestamp"]
            scans.append((int(ns.min()), int(ns.max())))
        elif topic == "/robot_description":
            description = msg.data
        elif topic == "/tf_static":
            static.extend(msg.transforms)
        elif topic == "/tf":
            dynamic.update((t.header.frame_id, t.child_frame_id) for t in msg.transforms)

    t = np.array(scans, dtype=np.int64)
    j = np.array(joint, dtype=np.int64)
    if len(t) < 2 or len(j) < 2:
        raise ValueError("insufficient LiDAR or joint timestamps")
    if np.any(np.diff(j) <= 0) or np.any(np.diff(t[:, 0]) <= 0):
        raise ValueError("nonmonotonic timestamps")
    errors = []
    missing = sorted(set(TOPICS) - count.keys())
    if missing:
        errors.append(f"missing topics {missing}")
    if count["/robot_description"] != 1 or not description.strip() or not static or not dynamic:
        errors.append("expected one robot description and nonempty TF streams")
    result = dict(count=count, publish_hz=(len(t) - 1) * 1e9 / (t[-1, 0] - t[0, 0]),
                  joint_max_gap_ms=np.diff(j).max() / 1e6, ptp_limits_ms=limits,
                  errors=errors, warnings=[])
    begin, end = t[0, 0], t[-1, 1]
    try:
        result["publishers"] = publishers(folder)
    except (ValueError, OSError) as e:
        errors.append(f"publishers {e}")
    try:
        result["windows"], begin, end = check_windows(folder, j, t)
    except MissingCoverage as e:
        result["missing_coverage"] = str(e)
    except (ValueError, KeyError, OSError) as e:
        errors.append(f"windows {e}")
    try:
        result["ptp_abs_ns"] = check_ptp(folder, begin, end, **limits, windows=result.get("windows", []))
        result["ptp_source"] = records(folder / "ptp.csv")[0]["source"]
    except (ValueError, KeyError, OSError) as e:
        errors.append(f"ptp {e}")
    try:
        plate, step = load_truth(folder)
        result["normal_and_step_mm"] = [plate.normal.tolist(), plate.height(step.corners).tolist()]
        if max(plate.uncertainty, step.uncertainty) > 2:
            result["warnings"].append("truth measurement uncertainty exceeds 2 mm")
    except (ValueError, KeyError, OSError) as e:
        errors.append(f"truth {e}")
    result["input_integrity"] = "fail" if errors or "missing_coverage" in result else "pass"
    return Capture(j, np.array(positions), t, description, static, dynamic, result)


def main(folder, bag, out, p95_ms=1.0, max_ms=2.0):
    folder, bag, out = folder.resolve(), bag.resolve(), out.resolve()
    out.mkdir(exist_ok=False)
    result = dict(input_integrity="fail")
    manifest = out / "SHA256SUMS"
    try:
        with manifest.open("x") as log:
            for path in evidence(folder, bag):
                print(sha256(path), path, sep="  ", file=log)
        capture = inspect_capture(folder, bag, dict(p95_ms=p95_ms, max_ms=max_ms))
        np.savetxt(out / "scans.csv", capture.scans, delimiter=",", fmt="%d",
                   header="start_ns,end_ns", comments="")
        result = capture.report
    except Exception as e:  # MCAP, ROS deserialization and malformed sidecars all block admission.
        result["errors"] = [f"{type(e).__name__}: {e}"]
    path = out / "result.json"
    path.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    with manifest.open("a") as log:
        print(sha256(path), path, sep="  ", file=log)
    print(json.dumps(result))
    return result["input_integrity"] != "pass"


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    for name in ["folder", "bag", "out"]:
        p.add_argument(name, type=Path)
    p.add_argument("--ptp-p95-ms", type=float, default=1.0)
    p.add_argument("--ptp-max-ms", type=float, default=2.0)
    a = p.parse_args()
    raise SystemExit(int(main(a.folder, a.bag, a.out, a.ptp_p95_ms, a.ptp_max_ms)))
