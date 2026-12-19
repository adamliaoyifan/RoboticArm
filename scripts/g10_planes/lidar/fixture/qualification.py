"""Offline U1 quantitative gate on a frozen Humble capture."""

import argparse
import hashlib
import json
import sys
from collections import defaultdict
from pathlib import Path
from xml.etree import ElementTree

import numpy as np
from scipy.spatial.transform import Rotation

import integrity
from bagread import read

# Use the workspace's URDF RPY and ROS xyzw conventions even before colcon install.
sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "src/luggage_description"))
from luggage_description.handeye_layer3 import T_t_q, T_xyz_rpy

RANGES_M = [0.30, 0.45, 0.60, 0.90, 1.20, 1.50]
ANGLES_DEG = [0, 30, 60, 90]
EDGE_MM = 10
COLUMN_MM = 10
MIN_SCANS = 3
MIN_COLUMNS = 30
MIN_PAIRS = 3
MEDIAN_LIMIT_MM = 5
P95_LIMIT_MM = 10
HIGH_MM = 15


def interpolate(times, positions, stamps):
    """Use integer nanosecond differences. Never clamp an out-of-history point."""
    if len(times) < 2 or np.any(np.diff(times) <= 0):
        raise ValueError("invalid joint history")
    hi = np.searchsorted(times, stamps)
    if (hi >= len(times)).any() or (stamps < times[0]).any():
        raise ValueError("unbracketed acquisition")
    lo = np.where(times[hi] == stamps, hi, hi - 1)
    gap = times[hi] - times[lo]
    if (gap > integrity.MAX_GAP_NS).any():
        raise ValueError("invalid joint bracket at acquisition")
    alpha = (stamps - times[lo]) / np.maximum(gap, 1)
    return positions[lo] + alpha[:, None] * (positions[hi] - positions[lo])


def vector(node, attr, default):
    raw = node.get(attr, default) if node is not None else default
    values = np.array([float(x) for x in raw.split()])
    if values.shape != (3,) or not np.isfinite(values).all():
        raise ValueError("invalid URDF vector")
    return values


def static_transforms(messages):
    frames = {}
    for msg in messages:
        t, q = msg.transform.translation, msg.transform.rotation
        xyz, xyzw = [t.x, t.y, t.z], [q.x, q.y, q.z, q.w]
        if not np.isfinite(xyz + xyzw).all() or abs(np.linalg.norm(xyzw) - 1) > 1e-6:
            raise ValueError("invalid static transform")
        parent, child = msg.header.frame_id, msg.child_frame_id
        pose = T_t_q(xyz, xyzw)
        old_parent, old_pose = frames.setdefault(child, (parent, pose))
        if old_parent != parent or not np.allclose(old_pose, pose, atol=1e-8, rtol=0):
            raise ValueError(f"conflicting static TF for {child}")
    return frames


def sensor_chain(capture):
    """Validate recorded TF against expanded URDF and fold adjacent fixed origins."""
    static = static_transforms(capture.static)
    parent, world_from_container = static.get("container_link", (None, None))
    if parent != "world":
        raise ValueError("expected world to container_link static TF")
    robot = ElementTree.fromstring(capture.description)
    joints = {}
    for joint in robot.findall("joint"):
        child = joint.find("child").attrib["link"]
        if child in joints:
            raise ValueError("multiple URDF parents")
        joints[child] = joint

    path = []
    child = "livox_frame"
    while child != "world":
        if child not in joints or len(path) >= len(joints):
            raise ValueError("broken world to livox_frame URDF chain")
        joint = joints[child]
        parent = joint.find("parent").attrib["link"]
        path.append((parent, child, joint))
        child = parent
    if "elfin_base_link" not in {child for _, child, _ in path}:
        raise ValueError("missing elfin_base_link")

    chain = []
    transform = np.linalg.inv(world_from_container)
    dynamic_children = {child for _, child in capture.dynamic}
    if "container_link" in dynamic_children:
        raise ValueError("moving container frame")
    for parent, child, joint in reversed(path):
        origin = joint.find("origin")
        pose = T_xyz_rpy(vector(origin, "xyz", "0 0 0"), vector(origin, "rpy", "0 0 0"))
        transform = transform @ pose
        if joint.get("type") == "fixed":
            frame, measured = static.get(child, (None, None))
            if (frame != parent or child in dynamic_children
                    or not np.allclose(pose, measured, rtol=0, atol=1e-6)):
                raise ValueError(f"URDF and recorded static TF disagree for {child}")
            continue
        if (joint.get("type") != "revolute" or len(chain) >= 6
                or joint.get("name") != integrity.JOINTS[len(chain)]
                or joint.find("mimic") is not None or child in static
                or {p for p, c in capture.dynamic if c == child} != {parent}):
            raise ValueError(f"unexpected moving joint or TF for {child}")
        axis = vector(joint.find("axis"), "xyz", "1 0 0")
        if abs(np.linalg.norm(axis) - 1) > 1e-6:
            raise ValueError("invalid URDF rotation axis")
        chain.append((transform, axis))
        transform = np.eye(4)
    if len(chain) != 6:
        raise ValueError("six measured arm joints required")
    return chain, transform


def project(model, q, xyz):
    """Apply T_container<-sensor to points and rotation alone to their rays."""
    chain, wrist_from_sensor = model
    rays = xyz @ wrist_from_sensor[:3, :3].T
    origins = np.broadcast_to(wrist_from_sensor[:3, 3], rays.shape)
    for i in reversed(range(6)):
        pose, axis = chain[i]
        motion = Rotation.from_rotvec(q[:, i, None] * axis).as_matrix()
        rotation = pose[:3, :3] @ motion
        origins = np.einsum("nij,nj->ni", rotation, origins) + pose[:3, 3]
        rays = np.einsum("nij,nj->ni", rotation, rays)
    return (origins + rays) * 1000, rays


def bins(values, edges):
    """Half-open bins with the last upper endpoint included."""
    index = np.searchsorted(edges, values, side="right") - 1
    return np.where(values == edges[-1], len(edges) - 2, index)


SAMPLE = np.dtype([
    ("scan", "i4"), ("line", "u1"), ("column", "i4", 2),
    ("edge", "?"), ("footprint", "?"), ("height_mm", "f8"), ("error_mm", "f8"),
])


def collect(groups, window, scan, data, capture, model, truth):
    plate, step = truth
    xyz = data["xyz"].astype(float)
    distance = np.linalg.norm(xyz, axis=1)
    valid = (distance >= RANGES_M[0]) & (distance <= RANGES_M[-1])
    if not valid.any():
        return
    data, distance = data[valid], distance[valid]
    q = interpolate(capture.times, capture.positions, data["timestamp"].astype(np.int64))
    points, rays = project(model, q, xyz[valid])
    margin = plate.margins(points, plate.normal).min(axis=1)
    inside = margin >= 0
    if not inside.any():
        return
    points = points[inside]
    margin = margin[inside]
    angle = np.degrees(np.arccos(np.clip(abs(rays[inside] @ plate.normal) / distance[inside], 0, 1)))
    ranges = bins(distance[inside], RANGES_M)
    angles = bins(angle, ANGLES_DEG)
    step_margin = step.margins(points, plate.normal).min(axis=1)
    sample = np.empty(len(points), dtype=SAMPLE)
    sample["scan"] = scan
    sample["line"] = data["line"][inside]
    sample["column"] = np.floor(points[:, :2] / COLUMN_MM)
    sample["height_mm"] = plate.height(points)
    sample["error_mm"] = sample["height_mm"]
    sample["edge"] = margin < EDGE_MM
    sample["footprint"] = step_margin >= 0
    if window[0] != "plate":
        sample["edge"] |= abs(step_margin) < EDGE_MM
    if window[0] == "step":
        top = sample["footprint"]
        sample["error_mm"][top] = step.height(points[top])
    for ri, ai in set(zip(ranges, angles)):
        groups[ri, ai, window].append(sample[(ranges == ri) & (angles == ai)])


def residuals(values):
    if not len(values):
        return {"count": 0}
    median, p95 = np.percentile(abs(values), [50, 95])
    return dict(count=len(values), signed_median_mm=float(np.median(values)),
                abs_median_mm=float(median), abs_p95_mm=float(p95))


def line_comparison(samples):
    """One median per scan/line/column. Pair in acquisition order without reuse."""
    columns = defaultdict(lambda: {1: defaultdict(list), 3: defaultdict(list)})
    for row in samples[np.isin(samples["line"], [1, 3])]:
        columns[tuple(row["column"])][row["line"]][row["scan"]].append(row["error_mm"])
    pairs = []
    for lines in columns.values():
        n = min(len(lines[1]), len(lines[3]))
        if n >= MIN_PAIRS:
            pairs.append([[np.median(v) for v in lines[line].values()][:n] for line in (1, 3)])
    result = dict(columns=len(pairs), pairs=sum(len(pair[0]) for pair in pairs))
    if pairs:
        one, three = np.concatenate(pairs, axis=1)
        result.update(line_1=residuals(one), line_3=residuals(three),
                      line_1_minus_3=residuals(one - three))
    return result


def persistent_columns(footprint):
    high = footprint[footprint["height_mm"] >= HIGH_MM]
    scans = defaultdict(set)
    for row in high:
        scans[tuple(row["column"])].add(row["scan"])
    return sum(len(ids) >= MIN_SCANS for ids in scans.values())


def within_limits(stats):
    return stats["abs_median_mm"] < MEDIAN_LIMIT_MM and stats["abs_p95_mm"] <= P95_LIMIT_MM


def score_window(phase, samples, truth):
    plate, step = truth
    interior = samples[~samples["edge"]]
    result = dict(edge=residuals(samples["error_mm"][samples["edge"]]),
                  interior=residuals(interior["error_mm"]))
    comparison = line_comparison(interior)
    result["line_comparison"] = comparison
    failures, missing = [], []

    def check_surface(name, rows):
        stats = residuals(rows["error_mm"])
        result[name] = stats
        stats["scans"] = len(np.unique(rows["scan"]))
        if stats["scans"] < MIN_SCANS:
            missing.append(name)
        elif not within_limits(stats):
            failures.append(name)
        return stats["scans"] >= MIN_SCANS

    if phase == "plate":
        check_surface("plane", interior)
        if comparison["columns"] < MIN_COLUMNS:
            missing.append("interior line pairs")
        elif not all(within_limits(comparison[key]) for key in ("line_1", "line_3")):
            failures.append("line residuals")
    else:
        footprint = interior[interior["footprint"]]
        surrounding = interior[~interior["footprint"]]
        if phase == "step":
            top = check_surface("step_top", footprint)
            base = check_surface("surrounding_plane", surrounding)
            if top and base:
                measured = float(np.median(footprint["height_mm"]) - np.median(surrounding["height_mm"]))
                expected = float(plate.height(step.centre))
                result.update(step_height_mm=measured, truth_step_mm=expected)
                # Allow sub-micrometre float32 roundoff at the two height endpoints.
                if not 19.9999 <= measured <= 30.0001 or abs(measured - expected) >= MEDIAN_LIMIT_MM:
                    failures.append("step height")
        else:
            check_surface("restored_plane", footprint)
            check_surface("whole_plane", interior)
            result["persistent_columns"] = persistent_columns(footprint)
            if result["persistent_columns"]:
                failures.append("persistent high surface")
    result.update(failures=failures, missing=missing,
                  verdict="FAIL" if failures else "NOT_EVALUATED" if missing else "PASS")
    return result


def speed(capture, begin, end):
    """Time-weighted mean of the largest absolute measured axis rate."""
    times = capture.times
    stamps = np.r_[begin, times[(times > begin) & (times < end)], end]
    q = interpolate(times, capture.positions, stamps)
    travel = np.max(abs(np.diff(q, axis=0)), axis=1).sum()
    return float(travel * 1e9 / (end - begin))


def evaluate(folder, bag, capture):
    truth = integrity.load_truth(folder)
    model = sensor_chain(capture)
    groups = defaultdict(list)
    windows = {}
    rates = {}
    for w in capture.report["windows"]:
        key = w["phase"], w["speed"]
        a, b = int(w["lower_ns"]), int(w["upper_ns"])
        windows[key] = a, b
        rates["_".join(key)] = speed(capture, a, b)
    for scan, (_, msg, received) in enumerate(read(bag, ["/livox/lidar"])):
        first, last = capture.scans[scan]
        for key, (a, b) in windows.items():
            if a <= first and last < b:
                collect(groups, key, scan, integrity.points(msg, received), capture, model, truth)
                break

    speeds_ok = all(0 < rates[p + "_slow"] < rates[p + "_fast"]
                    for p in ("plate", "step", "removed"))
    cells, envelope = [], []
    for ri in range(len(RANGES_M) - 1):
        for ai in range(len(ANGLES_DEG) - 1):
            bounds = dict(range_m=RANGES_M[ri:ri + 2], incidence_deg=ANGLES_DEG[ai:ai + 2])
            scores = {}
            for key in integrity.WINDOWS:
                chunks = groups.pop((ri, ai, key), [])
                samples = np.concatenate(chunks) if chunks else np.empty(0, dtype=SAMPLE)
                scores["_".join(key)] = score_window(key[0], samples, truth)
            states = {s["verdict"] for s in scores.values()}
            if "FAIL" in states:
                verdict = "FAIL"
            elif states != {"PASS"} or not speeds_ok:
                verdict = "NOT_EVALUATED"
            else:
                verdict = "PASS"
                envelope.append(bounds)
            cells.append(dict(**bounds, verdict=verdict, windows=scores))
    rejected = any(cell["verdict"] == "FAIL" for cell in cells)
    return dict(verdict="PASS" if envelope else "FAIL" if rejected else "NOT_EVALUATED",
                qualified_envelope=envelope, cells=cells,
                mean_peak_axis_rad_s=rates, distinct_motion_speeds=speeds_ok,
                robot_description_sha256=hashlib.sha256(capture.description.encode()).hexdigest())


def qualify(folder, bag, check, manifest_sha256=None):
    folder, bag, check = folder.resolve(), bag.resolve(), check.resolve()
    result = dict(schema="elfin.u1.qualification/1", verdict="FAIL", qualified_envelope=[],
                  frame="container_link", intervals="[lower,upper), last upper inclusive per axis")
    result["criteria"] = dict(
        abs_median_mm_lt=MEDIAN_LIMIT_MM, abs_p95_mm_lte=P95_LIMIT_MM,
        joint_gap_ns_lte=integrity.MAX_GAP_NS, edge_mm=EDGE_MM, column_mm=COLUMN_MM,
        min_scans=MIN_SCANS, min_pairs_per_column=MIN_PAIRS, min_columns=MIN_COLUMNS,
        persistent_height_mm_gte=HIGH_MM,
    )
    try:
        digest = integrity.verify_freeze(folder, bag, check)
        if manifest_sha256 is not None and digest != manifest_sha256:
            raise ValueError("SHA256SUMS differs from pinned digest")
        result["manifest_sha256"] = digest
        frozen = json.loads((check / "result.json").read_text())
        if frozen.get("errors"):
            result["errors"] = frozen["errors"]
            return result
        capture = integrity.inspect_capture(folder, bag, frozen["ptp_limits_ms"])
        if frozen != capture.report:
            raise ValueError("replayed integrity report differs from freeze")
        result["warnings"] = frozen["warnings"]
        result["criteria"]["ptp_limits_ms"] = frozen["ptp_limits_ms"]
        result["ptp_source"] = frozen["ptp_source"]
        if "missing_coverage" in frozen:
            result.update(verdict="NOT_EVALUATED", missing=frozen["missing_coverage"])
            return result
        if frozen["input_integrity"] != "pass":
            raise ValueError("input integrity failed")
        scores = evaluate(folder, bag, capture)
        if integrity.verify_freeze(folder, bag, check) != digest:
            raise ValueError("SHA256SUMS changed during evaluation")
        result.update(scores)
    except Exception as e:  # Fail closed, including unreadable or malformed evidence.
        result["errors"] = [f"{type(e).__name__}: {e}"]
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("folder", "bag", "check"):
        parser.add_argument(name, type=Path)
    parser.add_argument("--manifest-sha256")
    args = parser.parse_args()
    report = qualify(args.folder, args.bag, args.check, args.manifest_sha256)
    print(json.dumps(report, allow_nan=False))
    raise SystemExit(int(report["verdict"] != "PASS"))
