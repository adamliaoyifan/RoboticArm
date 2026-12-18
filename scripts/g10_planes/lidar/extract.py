import os
import struct
from pathlib import Path

import numpy as np

from fixture.bagread import read, stamp

folder = Path(os.environ["R6"]) / "F03A/cold"
a = np.load(folder / "frames.npz")
t = a["stamps"]
tf = a["transforms"]
with (folder / "clouds.bin").open("rb") as stream:
    counts = np.loadtxt("base10.csv", delimiter=",", skiprows=1, dtype=int)
    data = []
    j = skipped = 0
    err = 0
    for _, m in read(["/luggage/observation/lidar_points"]):
        if stamp(m) not in t:
            skipped += 1
            continue
        assert stamp(m) == t[j] and m.point_step == 26 and m.height == 1
        fields = {f.name: (f.offset, f.datatype) for f in m.fields}
        assert [fields[k] for k in ["x", "y", "z", "line"]] == [
            (0, 7),
            (4, 7),
            (8, 7),
            (17, 2),
        ]
        i, r, n, *origin = struct.unpack("<iii3d", stream.read(36))
        assert i == j and n == m.width
        p = np.fromfile(stream, "<f8", 3 * n).reshape(n, 3)
        xyz = np.ndarray((n, 3), "<f4", m.data, strides=(26, 4)).astype(float)
        line = np.ndarray(n, "u1", m.data, offset=17, strides=(26,))
        projected = xyz @ tf[j, :3, :3].T + tf[j, :3, 3]
        err = max(err, np.max(np.abs(p - projected)))
        assert err < 1e-9, err
        s = np.linalg.norm(p - origin, axis=1)
        assert sum(s >= 0.6) == counts[j, 2]
        mm = (p - [-0.745, -0.985, 0.53]) * 1000
        x, y, h = mm.T
        mask = (
            (x >= 0)
            & (x < 650)
            & (y >= 0)
            & (y < 700)
            & (s >= 0.6)
            & (h > 530)
            & (h < 1050)
        )
        data.append(
            np.column_stack(
                [
                    np.full(mask.sum(), i),
                    np.flatnonzero(mask),
                    line[mask],
                    s[mask],
                    mm[mask],
                ]
            )
        )
        j += 1
    assert j == 708 and skipped == 4 and not stream.read(1)
f, index, line, s, x, y, h = np.vstack(data).T
f, index, line = [u.astype(int) for u in (f, index, line)]
b = np.load(Path(os.environ["E"]) / "points.npz")
for name, arr in [("f", f), ("index", index), ("h", h), ("s", s)]:
    assert np.array_equal(arr, b[name]), name
np.savez_compressed("far.npz", f=f, index=index, line=line, s=s, x=x, y=y, h=h, t=t)
print(
    "frames skipped points max_xyz_delta_m",
    j,
    skipped,
    len(h),
    err,
    "line counts",
    np.bincount(line),
)
