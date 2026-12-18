import numpy as np
from model import grouped_median

from raw import N
from spatial import band, edge, elev, rows

out = []
for filename in (
    "plane-pairs-0.csv",
    "line-pairs-0.csv",
    "plane-pairs-1.csv",
    "line-pairs-1.csv",
):
    v = np.genfromtxt(filename, delimiter=",", names=True)
    ids, z = grouped_median(v["cell"].astype(int), v["delta"])
    counts = np.bincount(v["cell"].astype(int), minlength=N)[ids]
    for n in (1, 3):
        for region, mask in [
            ("band", band),
            ("interior", band & ~edge),
            ("valid", band & elev["valid"]),
        ]:
            m = mask[ids] & (counts >= n)
            out.append(
                {
                    "method": filename,
                    "minimum_pairs": n,
                    "region": region,
                    "columns": m.sum(),
                    "pairs": sum(counts[m]),
                    "positive": sum(z[m] > 0),
                    "delta_mm": np.median(z[m]) if m.any() else "",
                    "median_abs_mm": np.median(abs(z[m])) if m.any() else "",
                }
            )
rows("line-check.csv", out)
