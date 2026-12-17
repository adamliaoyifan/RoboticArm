"""Offline R1948 fixed-height diagnostic. No estimated quantity grants admission."""

import csv
import gzip
import json
from pathlib import Path
import time

import numpy as np
from luggage_mapping.plane_hypothesis import estimate_plane
from luggage_packing.clearance_report import clear_windows
from luggage_packing.height_envelope import build_height_envelope
from luggage_packing.support_report import SupportReporter
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.placement_prior.requests import admit_placement_targets
from luggage_planning.placement_prior.volume import _close_conservative_z_slits

from peak import inputs, enumerate_native


def windows(name, resolution):
    unique = {}
    with gzip.open(name + ".csv.gz", "rt") as stream:
        for row in csv.DictReader(stream):
            x, y, w, h = (int(row[k]) for k in ("x", "y", "w", "h"))
            unique.setdefault((x, y, w, h), row)
    rows = list(unique.values())
    return (
        np.array([r["id"] for r in rows]),
        np.array(
            [
                (x, y, round(float(r["peak"]) / resolution), w, h)
                for (x, y, w, h), r in unique.items()
            ]
        ),
        np.array([r["volume"] == "free" and r["reason"] == "unknown_above_floor" for r in rows]),
    )


def weights(count, extent):
    left = np.arange(count - int(np.ceil(extent)) + 1)[:, None] + (np.ceil(extent) - extent) / 2
    cells = np.arange(count)
    return np.clip(np.minimum(left + extent, cells + 1) - np.maximum(left, cells), 0, 1) / extent


def coverage(surface, planes, dims, boxes):
    x, y, _, w, h = boxes.T
    ny, nx = surface.state.shape
    masks = {}
    for p in planes:
        key = f"p{p.plane_id}_"
        masks[key + "seed"] = surface.plane_id == p.plane_id
        masks[key + "band"] = p.band_mask
        masks[key + "ring4"] = p.band_mask | p.mask4
        masks[key + "ring8"] = p.band_mask | p.mask8
        masks[key + "optimistic"] = p.band_mask | ((p.hole_id > 0) & (surface.state == "unknown"))
    scores = {k: np.zeros(len(x)) for k in masks}
    for dx, dy in (dims[:2], dims[1::-1]):
        wx = weights(nx, dx / surface.resolution_m)
        wy = weights(ny, dy / surface.resolution_m)
        selected = (w == nx - len(wx) + 1) & (h == ny - len(wy) + 1)
        for key, mask in masks.items():
            scores[key][selected] = (wy @ mask @ wx.T)[y[selected], x[selected]]
    return scores


def free_windows(mask, boxes, n):
    x, y, z, w, h = boxes.T
    free = np.zeros(len(boxes), bool)
    for level in np.unique(z):
        if level + n > len(mask):
            continue
        prefix = np.pad(mask[level : level + n].any(0), ((1, 0), (1, 0))).cumsum(0).cumsum(1)
        idx = z == level
        a, b = x[idx], y[idx]
        c, d = a + w[idx], b + h[idx]
        free[idx] = prefix[d, c] + prefix[b, a] == prefix[b, c] + prefix[d, a]
    return free


def ranking(ids, score, eligible):
    pos = np.flatnonzero(eligible)
    return pos[np.lexsort((ids[pos], -np.round(score[pos], 9)))]


def convert(value):
    return value.tolist()


def evaluate(name, snap, surface, dims, planes, env):
    res = surface.resolution_m
    ids, boxes, historical = windows(name, res)
    x, y, z, w, h = boxes.T
    historical &= z * res > 0.1
    before = free_windows(env.closed | ~env.active, boxes, env.required_cells)
    after = clear_windows(env, boxes, source=env.source)
    lost = np.flatnonzero(historical & before & ~after)
    with open(name + "-lost.csv", "w") as stream:
        writer = csv.writer(stream)
        writer.writerow("id x y z w h".split())
        for j in lost:
            writer.writerow([ids[j], *boxes[j]])
    if len(lost):
        j = lost[0]
        region = np.s_[z[j] : z[j] + env.required_cells, y[j] : y[j] + h[j], x[j] : x[j] + w[j]]
        np.savez_compressed(
            name + "-first.npz",
            id=ids[j],
            box=boxes[j],
            dims=dims,
            states=env.states[region],
            active=env.active[region],
            closed=env.closed[region],
            added=env.added[region],
        )
    metrics = dict(
        eligible=historical.sum(),
        clear_before=(historical & before).sum(),
        clear_after=(historical & after).sum(),
        lost=len(lost),
        gained=(historical & after & ~before).sum(),
    )
    levels = {round((p.reference_z_m - env.origin_xyz[2]) / res) + 1 for p in planes}
    (level,) = levels
    fixed = boxes.copy()
    fixed[:, 2] = level
    scores = coverage(surface, planes, dims, boxes)
    selected = np.flatnonzero(
        np.logical_or.reduce([scores[f"p{p.plane_id}_seed"] > 0 for p in planes])
    )
    native = free_windows((env.states != 1) | ~env.active, fixed, env.required_cells)
    clear = clear_windows(env, fixed, source=env.source)
    rotated = w != np.ceil(dims[0] / res)

    def pose(j):
        q = (0.0, 0.0, 2**-0.5, 2**-0.5) if rotated[j] else (0.0, 0.0, 0.0, 1.0)
        return Transform(
            (
                (x[j] + w[j] * 0.5) * res + env.origin_xyz[0],
                (y[j] + h[j] * 0.5) * res + env.origin_xyz[1],
                level * res + env.origin_xyz[2] + dims[2] / 2,
            ),
            q,
        )

    verdicts = []
    accepted = admit_placement_targets(
        snap.surface,
        dims,
        [pose(j) for j in selected],
        volume=snap.volume,
        on_verdict=verdicts.append,
    )
    assert len(selected) == len(verdicts) == len(accepted)
    legal = np.zeros(len(ids), bool)
    with gzip.open(name + ".jsonl.gz", "wt", compresslevel=1) as stream:
        for j, v in zip(selected, verdicts):
            legal[j] = (
                native[j] and v["reason"] != "outside_hull" and not v.get("penetration_columns")
            )
            stream.write(json.dumps(dict(v, id=ids[j]), default=convert) + "\n")
    eligible = legal & clear
    np.savez_compressed(
        name + ".npz",
        id=ids,
        boxes=boxes,
        native=native,
        clear=clear,
        legal=legal,
        eligible=eligible,
        **scores,
    )
    reporter = SupportReporter(surface, snap.volume, planes, env)
    result = dict(
        peak=metrics,
        level=level,
        tested=len(selected),
        native=legal.sum(),
        retained=eligible.sum(),
        accepted=ids[selected][list(accepted)].tolist(),
        tables={},
    )
    for p in planes:
        prefix = f"p{p.plane_id}_"
        group = eligible & (scores[prefix + "seed"] > 0)
        for variant in ("band", "ring4", "ring8", "optimistic"):
            key = prefix + variant
            score = scores[key]
            order = ranking(ids, score, group)
            result["tables"][key] = dict(
                total=len(order),
                ge60=(score[order] >= 0.6).sum(),
                top=[(ids[i], score[i]) for i in order[:8]],
            )
            if variant == "ring4" and len(order):
                j = order[0]
                center = np.array(pose(j).translation)
                half = np.array((dims[1], dims[0], dims[2]) if rotated[j] else dims) / 2
                report = reporter.report([center - half, center + half])
                Path(name + prefix + "report.json").write_text(json.dumps(report, default=convert))
    return result


def run():
    snap, surface, sizes = inputs()
    enumerate_native(snap, sizes)
    start = time.monotonic()
    volume = snap.volume
    planes = [estimate_plane(surface, volume, p) for p in (1, 3)]
    shape = volume.dimensions_xyz[::-1]
    states = np.frombuffer(volume.states, "u1").reshape(shape)
    active = np.asarray(volume.active, bool).reshape(shape)
    closed = _close_conservative_z_slits(active & (states != 1), active, 4)
    results = {}
    for name, dims in sizes.items():
        env = build_height_envelope(
            source=str(surface.source),
            active=active,
            states=states,
            closed=closed,
            origin_xyz=volume.origin_container,
            resolution_m=volume.resolution_m,
            ceiling_z=surface.ceiling_z_container_m,
            box_height_m=dims[2],
        )
        results[name] = evaluate(name, snap, surface, dims, planes, env)
        print(name, time.monotonic() - start, flush=True)
    Path("result.json").write_text(json.dumps(results, default=convert, indent=2))
    Path("elapsed").write_text(str(time.monotonic() - start))


if __name__ == "__main__":
    run()
