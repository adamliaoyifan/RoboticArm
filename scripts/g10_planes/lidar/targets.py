import os
from pathlib import Path

import numpy as np

from raw import N, zones

E = Path(os.environ["E"])
r = np.load(E / "range-audit.npz")
b = zones["band"]
target = b & (r["label"] == "cleared")
assert target.sum() == 264
c = np.arange(N)
q = np.fromfile(E / "rays.bin", "<f4").reshape(-1, 6)
f, ix, col, k = q[:, :4].T.astype(int)
m = target[col] & (r["z"][col] == k) & (r["ev"][f, col] == -1)
assert len(np.unique(f[m] * N + col[m])) == sum((r["ev"][:, target] == -1).ravel())
np.savetxt("targets.txt", np.c_[f[m], ix[m], col[m], k[m]], fmt="%d")
a = np.load(E / "range.npz")
z = np.ceil(np.nan_to_num(a["mu"].ravel()) / 10 - 1e-9).astype(int) - 1
for mm in [10, 20]:
    valid = a["valid"].ravel() & b
    i = c[valid]
    cells = np.unique(
        np.c_[i % 65 // (mm // 10), i // 65 // (mm // 10), z[i] // (mm // 10)], axis=0
    )
    np.savetxt(f"layer{mm}.txt", cells, fmt="%d")
