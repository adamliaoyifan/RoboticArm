"""Offline relative calibration. Labels are supplied separately from the fit."""

import json
import time
from hashlib import sha256
from typing import NamedTuple

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from luggage_description.sensor_extrinsics import coarse_preview, load_profile, save_profile


class Correction(NamedTuple):
    rotation: np.ndarray
    translation: np.ndarray
    gain: float = 1.0


IDENTITY = Correction(np.eye(3), np.zeros(3))


def project(data, correction):
    R, t, gain = correction
    poses = data["poses"]
    rotations = poses[:, :3, :3] @ R
    offsets = poses[:, :3, :3] @ t + poses[:, :3, 3]
    idx = data["index"]
    return np.einsum("ijk,ik->ij", rotations[idx], data["xyz"] * gain) + offsets[idx]


def region(points, bounds):
    keep = np.ones(len(points), bool)
    for column, (lo, hi) in enumerate(zip(*bounds)):
        if lo is not None:
            keep &= points[:, column] > lo
        if hi is not None:
            keep &= points[:, column] < hi
    return points[keep]


def grid(points):
    """Upper median per centimetre cell. Signed coordinates use separate 32-bit fields."""
    x, y = np.floor(points[:, :2] * 100).astype(np.int64).T
    keys = (x << 32) | (y & 0xFFFFFFFF)
    order = np.lexsort((points[:, 2], keys))
    cells, start, count = np.unique(keys[order], return_index=True, return_counts=True)
    return cells, points[order[start + count // 2]]


def plane(points):
    mask = np.ones(len(points), bool)
    for limit in (0.04, 0.025, 0.02, 0.02):
        subset = points[mask]
        A = np.column_stack([subset[:, :2], np.ones(len(subset))])
        b, _, rank, _ = np.linalg.lstsq(A, subset[:, 2], rcond=None)
        if rank < 3:
            raise ValueError("degenerate plane")
        normal = np.array([-b[0], -b[1], 1.0])
        offset = b[2] / np.linalg.norm(normal)
        normal /= np.linalg.norm(normal)
        mask = np.abs(points @ normal - offset) < limit
    return normal, offset, mask


def landmarks(points, bounds):
    box = region(points, bounds["case"])
    features = {}
    if len(box) >= 80:
        _, _, mask = plane(box)
        if mask.sum() >= 80:
            top = box[mask]
            mid = np.percentile(top[:, :2], [2, 98], axis=0).mean(axis=0)
            features["center"] = np.r_[mid, np.median(top[:, 2])]
    return features


def paired_leg(a, b, limits):
    """Compare the same vertical sections. A missing section cannot vote on either side."""
    cuts = np.linspace(limits[0][2], limits[1][2], 6)
    clouds = [region(p, limits) for p in (a, b)]
    pairs = []
    counts = []
    for lo, hi in zip(cuts, cuts[1:]):
        parts = [p[(p[:, 2] >= lo) & (p[:, 2] < hi)] for p in clouds]
        counts.append([len(p) for p in parts])
        if min(counts[-1]) >= 2:
            pairs.append([np.median(p, axis=0) for p in parts])
    if len(pairs) < 4:
        return None, counts
    if np.any(np.linalg.norm(np.ptp(np.asarray(pairs)[:, :, :2], axis=0), axis=1) > 0.065):
        return None, counts
    return np.median(pairs, axis=0), counts


def align_planes(camera, lidar):
    n0, h0 = camera
    n1, h1 = lidar
    if abs(h0) < 1e-6 or h1 / h0 <= 0:
        raise ValueError("invalid floor distance")
    R = Rotation.align_vectors(n1[None], n0[None])[0].as_matrix()
    return Correction(R, (h1 - h0) * n1), Correction(R, np.zeros(3), h1 / h0)


def horizontal(model, normal, pairs):
    """Two translations and yaw preserving the calibrated plane."""
    u = np.cross(normal, np.eye(3)[np.argmin(abs(normal))])
    u /= np.linalg.norm(u)
    v = np.cross(normal, u)

    def delta(x):
        return Rotation.from_rotvec(normal * np.deg2rad(x[0])).as_matrix(), 0.01 * (
            u * x[1] + v * x[2]
        )

    def residual(x):
        R, t = delta(x)
        return np.concatenate(
            [
                (pose[:2, :3] @ (R @ src + t) + pose[:2, 3] - dst[:2]) / 0.01
                for src, dst, pose in pairs
            ]
        )

    if len(pairs) < 2:
        raise ValueError("missing landmarks")
    fit = least_squares(residual, np.zeros(3), loss="soft_l1")
    singular = np.linalg.svd(fit.jac, compute_uv=False)
    if not fit.success or singular[-1] <= singular[0] * 1e-6:
        raise ValueError("unobservable horizontal motion")
    R, t = delta(fit.x)
    return Correction(R @ model.rotation, R @ model.translation + t, model.gain), singular.tolist()


def solve(samples, labels):
    bounds = labels["bounds_m"]
    data = samples[labels["floor"]]
    T = data["poses"][0]

    def optical_plane(points):
        selected = grid(region(points, bounds["floor"]))[1]
        n, h, _ = plane(selected)
        return n @ T[:3, :3], h - n @ T[:3, 3]

    cam = optical_plane(project(data, IDENTITY))
    lid = optical_plane(data["lidar"])
    rigid, scale = align_planes(cam, lid)
    models = {
        "raw": IDENTITY,
        "shift": Correction(np.eye(3), rigid.translation),
        "rigid": rigid,
        "scale": scale,
    }
    report = {
        "camera_distance_m": float(cam[1]),
        "lidar_distance_m": float(lid[1]),
        "frozen": ["lidar", "rigid.gain", "scale.normal_translation"],
    }
    for name, model in [("rigid", rigid), ("scale", scale)]:
        pairs = []
        for i in labels["features"]:
            data = samples[i]
            T = data["poses"][0]
            points = project(data, model)
            a = landmarks(points, bounds)
            b = landmarks(data["lidar"], bounds)
            leg, counts = paired_leg(points, data["lidar"], bounds["leg"])
            report[f"{name}_leg_counts_{i}"] = counts
            if leg is not None:
                a["leg"], b["leg"] = leg
            for key in ("center", "leg"):
                if key not in a or key not in b:
                    raise ValueError("missing " + key)
                pairs.append((T[:3, :3].T @ (a[key] - T[:3, 3]), b[key], T))
        models[name + "_full"], report[name + "_horizontal_singular"] = horizontal(
            model, lid[0], pairs
        )
    return models, report


def score(data, models, bounds, pickup, save=None):
    clouds = {"lidar": data["lidar"]}
    clouds.update({k: project(data, m) for k, m in models.items()})
    rows = {k: {} for k in models}
    arrays = {}
    for name in (("floor", "case") if pickup else ("uld", "red")):
        bins = {k: grid(region(p, bounds[name])) for k, p in clouds.items()}
        keys, ref = bins["lidar"]
        common = keys
        for ids, _ in bins.values():
            common = np.intersect1d(common, ids, assume_unique=True)
        height = ref[np.searchsorted(keys, common), 2]
        arrays[name + "_cells"] = common
        for k in models:
            ids, pts = bins[k]
            err = (pts[np.searchsorted(ids, common), 2] - height) * 1000
            arrays[name + "_" + k] = err
            result = dict(n=len(common), paired=len(np.intersect1d(keys, ids, assume_unique=True)))
            if len(err) >= 100:
                result["median"], result["p95"] = np.percentile(abs(err), [50, 95]).tolist()
            rows[k][name] = result
    if pickup:
        feats = {k: landmarks(p, bounds) for k, p in clouds.items()}
        for k in models:
            pair, counts = paired_leg(clouds[k], clouds["lidar"], bounds["leg"])
            rows[k]["leg_counts"] = counts
            if pair is not None:
                rows[k]["leg"] = float(1000 * np.linalg.norm(pair[0, :2] - pair[1, :2]))
            rows[k]["features"] = {name: point.tolist() for name, point in feats[k].items()}
            for name in feats["lidar"].keys() & feats[k].keys():
                rows[k][name] = float(
                    1000 * np.linalg.norm((feats[k][name] - feats["lidar"][name])[:2])
                )
    if save:
        np.savez(save, **arrays)
    return rows


def verdict(rows, labels, k):
    pickup, transfer = labels["pickup"], labels["transfer"]
    limits = {"floor": (6, 16), "case": (8, 25), "uld": (8, None), "red": (None, None)}
    failures = []
    missing = []
    metrics = {}

    def value(i, key):
        return rows[i][k][key].get("median")

    valid = [
        i
        for i in pickup
        if all(value(i, s) is not None for s in ("floor", "case")) and "center" in rows[i][k]
    ]
    improved = [
        i
        for i in valid
        if all(value(i, s) < rows[i]["raw"][s]["median"] for s in ("floor", "case"))
    ]
    if len(valid) < 12:
        missing.append("pickup")
    elif len(improved) < 12:
        failures.append("improvement")
    for s, (median_limit, p95_limit) in limits.items():
        group = pickup if s in ("floor", "case") else transfer
        vals = [rows[i][k][s] for i in group if value(i, s) is not None]
        if len(vals) < (12 if group is pickup else 2):
            missing.append(s)
            continue
        m, p = np.median([[a["median"], a["p95"]] for a in vals], axis=0)
        paired = sum(rows[i][k][s]["paired"] for i in group)
        raw = sum(rows[i]["raw"][s]["paired"] for i in group)
        metrics[s] = dict(median=m, p95=p, paired=paired, baseline=raw)
        if paired < 0.9 * raw:
            failures.append(s + "_coverage")
        if s == "red":
            median_limit = np.median([rows[i]["raw"][s]["median"] for i in group])
        if m > median_limit:
            failures.append(s + "_median")
        if p95_limit and p > p95_limit:
            failures.append(s + "_p95")
    for s, count, limit in [("leg", 4, 12), ("center", 12, 10)]:
        vals = [rows[i][k][s] for i in pickup if s in rows[i][k] and s in rows[i]["raw"]]
        if len(vals) < count:
            missing.append(s)
        if vals:
            metrics[s] = dict(n=len(vals), median=np.median(vals))
            if np.median(vals) > limit:
                failures.append(s)
    status = "not_evaluated" if missing else "failed" if failures else "passed"
    return dict(status=status, metrics=metrics, improved=improved, missing=missing, failed=failures)


def plot_errors(out, labels):
    """Show signed errors on exactly the common cells used in scoring."""
    from matplotlib.figure import Figure

    fig = Figure(figsize=(11, 6), layout="constrained")
    axes = fig.subplots(2, 2)
    for ax, group, surface, title in zip(
        axes.flat,
        ("pickup", "pickup", "transfer", "transfer"),
        ("floor", "case", "uld", "red"),
        ("Pickup floor", "Pink suitcase", "ULD floor", "Near ULD surface"),
    ):
        errors = {k: [] for k in ("raw", "rigid_full", "scale_full")}
        for i in labels[group]:
            with np.load(out / f"cells{i}.npz") as cells:
                if len(cells[surface + "_cells"]) >= 100:
                    for k in errors:
                        errors[k].append(cells[surface + "_" + k])
        for k, colour in zip(errors, ("#67748a", "#bf660b", "#008275")):
            if errors[k]:
                # Each window carries the same mass, irrespective of sample density.
                x = np.linspace(-110, 110, 441)
                curves = [np.searchsorted(np.sort(e), x) / len(e) for e in errors[k]]
                ax.plot(x, np.mean(curves, axis=0), label=k, color=colour)
        ax.axvline(0, color="black", alpha=0.25)
        ax.set(
            title=f'{title} ({len(errors["raw"])} windows)',
            xlabel="Depth minus LiDAR (mm)",
            ylabel="Cumulative fraction",
        )
    axes[0, 0].legend()
    fig.savefig(out / "layers.png", dpi=120)


def evaluate(out, base):
    labels = json.loads((out / "split.json").read_text())
    if base.profile_sha256 != labels["profile"] or (out / "decision.json").exists():
        raise ValueError("mismatched profile or reused output directory")

    def read(i):
        with np.load(out / f"input{i}.npz") as data:
            return dict(data)

    def write(name, obj):
        blob = json.dumps(obj, indent=2, allow_nan=False).encode()
        (out / name).write_bytes(blob)
        return sha256(blob).hexdigest()

    start = time.monotonic()
    train = {i: read(i) for i in [labels["floor"], *labels["features"]]}
    try:
        models, diagnostics = solve(train, labels)
    except ValueError as err:
        write("decision.json", dict(status="not_evaluated", reason=str(err)))
        raise
    diagnostics["models"] = {
        k: dict(rotation=m.rotation.tolist(), translation=m.translation.tolist(), gain=m.gain)
        for k, m in models.items()
    }
    write("observability.json", diagnostics)
    rows = {}
    for i in labels["pickup"] + labels["transfer"]:
        rows[i] = score(
            read(i), models, labels["bounds_m"], i in labels["pickup"], out / f"cells{i}.npz"
        )
    results = {k: verdict(rows, labels, k) for k in models}
    digest = write("metrics.json", dict(results=results, windows=rows))
    elapsed = time.monotonic() - start
    chosen = next(
        (k for k in ("rigid_full", "scale_full") if results[k]["status"] == "passed"), None
    )
    decision = dict(
        selected=chosen, elapsed_s=elapsed, report_sha256=digest, operator_review_required=True
    )
    if elapsed > 120:
        decision.update(selected=None, status="failed", reason="budget")
    elif chosen:
        candidate = coarse_preview(
            base,
            *models[chosen],
            frozen_dofs=["gain" if chosen == "rigid_full" else "normal_translation"],
            report_sha256=digest,
        )
        tmp = out / "candidate.tmp"
        save_profile(candidate, tmp)
        loaded = load_profile(tmp, source_sha256=base.source_sha256)
        delta = np.linalg.inv(base.transform("camera")) @ loaded.transform("camera")
        models[chosen] = Correction(delta[:3, :3], delta[:3, 3], loaded.gain)
        reloaded = {}
        for i, row in rows.items():
            again = score(read(i), models, labels["bounds_m"], i in labels["pickup"])
            reloaded[i] = again
            for field in ("floor", "case", "uld", "red"):
                if field in row[chosen] and not np.allclose(
                    list(again[chosen][field].values()),
                    list(row[chosen][field].values()),
                    atol=1e-6,
                    rtol=0,
                ):
                    raise ValueError("reloaded score changed")
        if verdict(reloaded, labels, chosen)["status"] != "passed":
            raise ValueError("profile failed recheck")
        tmp.rename(out / "coarse_preview.yaml")
        decision["status"] = "passed"
    else:
        decision["status"] = results["scale_full"]["status"]
    write("decision.json", decision)
    plot_errors(out, labels)
    print(decision)
