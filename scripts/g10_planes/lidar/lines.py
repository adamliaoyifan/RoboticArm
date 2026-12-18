import os

import numpy as np
from model import grouped_median

from raw import zones
from spatial import band, c, edge, elev, f, h, line, rows, s, t, x, y

origins = np.load(os.environ["R6"] + "/F03A/cold/frames.npz")["transforms"][:, :3, 3]
directions = (np.c_[x, y, h] * 0.001 + [-0.745, -0.985, 0.53] - origins[f]) / s[:, None]


def pairs():
    a = []
    for i in np.unique(c):
        inside = (c == i) & (h >= 660) & (h <= 860)
        j = np.where(inside & (line == 1))[0]
        k = np.where(inside & (line == 3))[0]
        if not len(j) * len(k):
            continue
        d = np.hypot(x[j, None] - x[k], y[j, None] - y[k])
        u, v = np.where(d <= 1)
        for left, right in zip(j[u], k[v]):
            angle = np.degrees(
                np.arccos(np.clip(directions[left] @ directions[right], -1, 1))
            )
            a.append(
                {
                    "cell": i,
                    "one": left,
                    "three": right,
                    "dxy": np.hypot(x[left] - x[right], y[left] - y[right]),
                    "r1": s[left],
                    "r3": s[right],
                    "dt": abs(t[f[left]] - t[f[right]]) * 1e-9,
                    "angle": angle,
                    "z1": h[left],
                    "z3": h[right],
                    "delta": h[right] - h[left],
                    "frame1": f[left],
                    "frame3": f[right],
                }
            )
    return sorted(a, key=lambda a: (a["dxy"], a["one"], a["three"]))


def subset(pairs, view):
    used = set()
    for p in pairs:
        if view and (abs(p["r1"] - p["r3"]) > 0.05 or p["angle"] > 5):
            continue
        if view == 2 and p["dt"] > 1:
            continue
        if view == 3 and p["dt"] != 0:
            continue
        if p["one"] in used or p["three"] in used:
            continue
        used.update((p["one"], p["three"]))
        yield p


def main():
    allpairs = pairs()
    report = []
    for view in (0, 1, 2, 3):
        a = list(subset(allpairs, view))
        if not a:
            continue
        rows(f"line-pairs-{view}.csv", a)
        ids, delta = grouped_median(
            np.array([p["cell"] for p in a]), np.array([p["delta"] for p in a])
        )
        for region, m in [
            ("band", band),
            ("interior", band & ~edge),
            ("valid", band & elev["valid"]),
            ("red", zones["red"]),
            ("roi", zones["roi"]),
        ]:
            d = delta[m[ids]]
            if not len(d):
                continue
            report.append(
                {
                    "view": view,
                    "region": region,
                    "pairs": sum(m[p["cell"]] for p in a),
                    "columns": len(d),
                    "median_signed": np.median(d),
                    "median_absolute": np.median(abs(d)),
                    "p95_absolute": np.percentile(abs(d), 95),
                    "positive": sum(d > 0),
                }
            )
    rows("lines.csv", report)


if __name__ == "__main__":
    main()
