import os
import struct

import numpy as np
from model import grouped_median
from scipy.spatial import cKDTree

from fixture.bagread import read as messages
from fixture.bagread import stamp
from lines import subset
from raw import N, zones
from spatial import band, edge, elev, rows, t


def points():
    result = []
    with open(os.environ["R6"] + "/F03A/cold/clouds.bin", "rb") as fp:
        n = 0
        for _, msg in messages(["/luggage/observation/lidar_points"]):
            if stamp(msg) not in t:
                continue
            i, _r, total, *origin = struct.unpack("<iii3d", fp.read(36))
            assert i == n and total == msg.width and t[i] == stamp(msg)
            p = np.fromfile(fp, "<f8", total * 3).reshape(-1, 3)
            delta = p - origin
            distance = np.linalg.norm(delta, axis=1)
            line = np.ndarray(total, "u1", msg.data, offset=17, strides=(26,))
            keep = (
                (distance >= 0.6)
                & (p[:, 2] >= 1.23)
                & (p[:, 2] < 1.51)
                & np.isin(line, [1, 3])
                & (abs(delta[:, 2]) > 1e-9)
            )
            ids = np.where(keep)[0]
            ray = delta[ids]
            scale = (1.29 - origin[2]) / ray[:, 2]
            q = (origin[:2] + scale[:, None] * ray[:, :2] + [0.745, 0.985]) * 1000
            m = (
                (scale > 0)
                & (q[:, 0] >= 0)
                & (q[:, 0] < 650)
                & (q[:, 1] >= 0)
                & (q[:, 1] < 700)
            )
            j = ids[m]
            result.append(
                np.c_[
                    np.full(len(j), i),
                    j,
                    line[j],
                    distance[j],
                    (p[j, 2] - 0.53) * 1000,
                    q[m],
                    delta[j] / distance[j, None],
                ]
            )
            n += 1
        assert n == 708
    return np.vstack(result)


def compare():
    p = points()
    np.save("projected.npy", p)
    col = (p[:, 5] // 10 + 65 * (p[:, 6] // 10)).astype(int)
    candidates = []
    for i in np.unique(col):
        j, k = [np.where((col == i) & (p[:, 2] == l))[0] for l in [1, 3]]
        if not len(j) * len(k):
            continue
        near = cKDTree(p[j, 5:7]).sparse_distance_matrix(
            cKDTree(p[k, 5:7]), 2, output_type="coo_matrix"
        )
        for a, b, d in zip(j[near.row], k[near.col], near.data):
            l, r = p[a], p[b]
            candidates.append(
                {
                    "cell": i,
                    "one": a,
                    "three": b,
                    "dxy": d,
                    "r1": l[3],
                    "r3": r[3],
                    "dt": abs(t[int(l[0])] - t[int(r[0])]) * 1e-9,
                    "angle": np.degrees(np.arccos(np.clip(l[7:] @ r[7:], -1, 1))),
                    "z1": l[4],
                    "z3": r[4],
                    "delta": r[4] - l[4],
                    "frame1": int(l[0]),
                    "frame3": int(r[0]),
                }
            )
    candidates.sort(key=lambda p: (p["dxy"], p["one"], p["three"]))
    report = []
    for radius in [1, 2]:
        for view in [0, 1, 2, 3]:
            pairs = list(subset([q for q in candidates if q["dxy"] <= radius], view))
            if not pairs:
                continue
            if radius == 1:
                rows(f"plane-pairs-{view}.csv", pairs)
            keys = np.array([q["cell"] for q in pairs])
            ids, deltas = grouped_median(keys, np.array([q["delta"] for q in pairs]))
            counts = np.bincount(keys, minlength=N)[ids]
            for region, mask in [
                ("band", band),
                ("interior", band & ~edge),
                ("valid", band & elev["valid"]),
                ("red", zones["red"]),
            ]:
                m = mask[ids] & (counts >= 3)
                d = deltas[m]
                report.append(
                    {
                        "radius": radius,
                        "view": view,
                        "region": region,
                        "pairs": counts[m].sum(),
                        "cells": len(d),
                        "positive": sum(d > 0),
                        "median_signed": np.median(d) if len(d) else "",
                        "median_abs": np.median(abs(d)) if len(d) else "",
                    }
                )
    rows("reference-lines.csv", report)


if __name__ == "__main__":
    compare()
