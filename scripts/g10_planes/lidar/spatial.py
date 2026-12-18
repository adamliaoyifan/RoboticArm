import csv
import os

import numpy as np
from model import grouped_median
from scipy.ndimage import binary_closing, binary_fill_holes, distance_transform_edt

from raw import N, read, zones


def rows(path, data):
    with open(path, "w") as out:
        w = csv.DictWriter(out, fieldnames=list(data[0]))
        w.writeheader()
        w.writerows(data)


a = np.load("far.npz")
x, y, h, f, line, s, t = [a[k] for k in ("x", "y", "h", "f", "line", "s", "t")]
c = (x // 10 + 65 * (y // 10)).astype(int)
elev = read(os.environ["E"] + "/range")
band = zones["band"]
foot = (band | zones["hole"]).reshape(70, 65)
solid = binary_fill_holes(binary_closing(foot, np.ones((3, 3))))
distance = distance_transform_edt(solid).ravel() * 10
edge = distance <= 20
assert solid.ravel()[band].all()


def modes(v):
    z = np.sort(v)
    options = []
    for i in range(3, len(z) - 2):
        if z[i] - z[i - 1] < 10:
            continue
        lo, hi = np.median(z[:i]), np.median(z[i:])
        if hi - lo < 20:
            continue
        if np.median(abs(z[:i] - lo)) > 5 or np.median(abs(z[i:] - hi)) > 5:
            continue
        options.append((z[i] - z[i - 1], lo, hi, i, len(z) - i))
    return max(options, default=(np.nan, np.nan, np.nan, 0, 0))


def classify():
    k, z = grouped_median(f * N + c, h)
    data = []
    for i in np.where(band & elev["conflict"])[0]:
        height = z[(k % N == i) & (z >= 660) & (z <= 860)]
        gap, lo, hi, nlo, nhi = modes(height)
        loc = "edge" if edge[i] else "interior"
        label = loc + ("_dual" if nlo else "_unresolved")
        data.append(
            {
                "x": i % 65,
                "y": i // 65,
                "cell": i,
                "label": label,
                "boundary_mm": distance[i],
                "frames": len(height),
                "p10": np.percentile(height, 10),
                "p50": np.median(height),
                "p90": np.percentile(height, 90),
                "gap_mm": gap,
                "low_mm": lo,
                "high_mm": hi,
                "nlow": nlo,
                "nhigh": nhi,
            }
        )
    assert len(data) == 123
    rows("conflicts.csv", data)
    dual = np.zeros(N, bool)
    for d in data:
        dual[d["cell"]] = bool(d["nlow"])
    for limit in (10, 20, 30):
        for name, m in [("edge", distance <= limit), ("interior", distance > limit)]:
            m = m & band
            b = m & elev["conflict"]
            print(
                "edge mm",
                limit,
                name,
                "cells conflict dual",
                sum(m),
                sum(b),
                sum(b & dual),
            )
    np.savez("regions.npz", edge=edge, distance=distance, dual=dual, solid=solid)


if __name__ == "__main__":
    classify()
