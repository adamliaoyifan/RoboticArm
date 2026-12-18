import json
import os
from pathlib import Path

import numpy as np

from raw import N, zones
from spatial import band, elev, rows


def grid(p, mm):
    shape = (159, 197, 149) if mm == 10 else (80, 99, 75)
    return np.fromfile(p + ".u8", "u1").reshape(shape)


def region():
    area = np.zeros((70, 65), bool)
    n = 0
    fixed = Path(os.environ["D"]) / "run1/fixed.jsonl"
    for r in map(json.loads, fixed.read_text().splitlines()):
        if r["name"] != "D47" or r["angle"] != 90:
            continue
        centre = np.array(r["center_container"][:2]) + [0.745, 0.985]
        half = np.array(r["nominal_dimensions_wdh"][1::-1]) * 0.5
        x0, y0 = np.floor((centre - half) * 100 + 1e-9).astype(int)
        x1, y1 = np.ceil((centre + half) * 100 - 1e-9).astype(int)
        assert 0 <= x0 < x1 <= 65 and 0 <= y0 < y1 <= 70
        area[y0:y1, x0:x1] = True
        n += 1
    assert n == 212
    return area.ravel()


def metrics(name, mm):
    g = grid(name, mm)
    k = mm // 10
    xx, yy = np.arange(N) % 65 // k, np.arange(N) // 65 // k
    is_unknown = (g == 0).any(0) & ~(g == 2).any(0)
    unknown = is_unknown[yy, xx]
    r = region()
    cells = np.flatnonzero(elev["valid"] & band)
    z = (np.ceil(elev["mu"][cells] / 10 - 1e-9).astype(int) - 1) // k
    keys = np.c_[xx[cells], yy[cells], z]
    xyz, inv = np.unique(keys, axis=0, return_inverse=True)
    assert np.array_equal(xyz, np.loadtxt(f"layer{mm}.txt", dtype=int))
    final = g[xyz[:, 2], xyz[:, 1], xyz[:, 0]]
    if name == "base10":
        assert (
            Path("base10.u8").read_bytes()
            == (Path(os.environ["E"]) / "range.u8").read_bytes()
        )
        assert sum(unknown & r) == 569
        a = np.load(Path(os.environ["E"]) / "range-audit.npz")
        ever = (a["states"][:, cells] == 2).any(0)
        assert np.all((final[inv] == 2) == (a["label"][cells] == "occupied"))
    else:
        states = np.fromfile(name + ".states", "u1").reshape(708, len(xyz))
        assert np.array_equal(states[-1], final)
        ever = (states[:, inv] == 2).any(0)
    kept = final[inv] == 2
    cleared = ever & (final[inv] == 1)
    ix = np.flatnonzero(r)
    union = np.unique(np.c_[yy[ix], xx[ix]], axis=0)
    cols = g[:, yy, xx]
    high = (cols[770 // mm : 980 // mm] == 2).any(0)
    certain = (cols[(770 + mm - 1) // mm : 980 // mm] == 2).any(0)
    np.savez(
        name + "-fixed.npz",
        cells=cells,
        kept=kept,
        cleared=cleared,
        unknown=unknown,
        high=high,
        certain=certain,
    )
    return {
        "name": name,
        "mm": mm,
        "targets": len(cells),
        "kept": kept.sum(),
        "cleared": sum(cleared),
        "free": sum(final[inv] == 1),
        "unknown": sum(final[inv] == 0),
        "native_targets": len(xyz),
        "native_kept": sum(final == 2),
        "native_cleared": len(np.unique(inv[cleared])),
        "band_unknown": sum(band & unknown),
        "footprint_xy": sum(r),
        "footprint_unknown": sum(unknown & r),
        "footprint_native": len(union),
        "footprint_native_unknown": is_unknown[union[:, 0], union[:, 1]].sum(),
        "band_high_overlap": sum(high & band),
        "band_high_contained": sum(certain & band),
        "red_high_overlap": sum(high & zones["red"]),
        "red_high_contained": sum(certain & zones["red"]),
        "global_unknown": int((g == 0).sum()),
        "global_free": int((g == 1).sum()),
        "global_occupied": int((g == 2).sum()),
    }


def perf():
    logs = []
    for name in ["base10", "rec20", "native"]:
        d = np.loadtxt(name + ".csv", delimiter=",", skiprows=1, dtype=np.int64)
        assert (d[:, 0] == np.arange(708)).all() and np.all(d[:, 2] > 0)
        dt = (d[:, 5] + d[:, 6]) / 1e6
        logs.append(
            {
                "name": name,
                "frames": len(d),
                "zero_keys": sum((d[:, 3] + d[:, 4]) == 0),
                "p50_ms": np.median(dt),
                "p95_ms": np.percentile(dt, 95),
                "over100": sum(dt > 100),
            }
        )
    rows("timing-summary.csv", logs)


if __name__ == "__main__":
    perf()
    rows(
        "grid.csv",
        [metrics("base10", 10), metrics("rec20", 20), metrics("bounded", 10)],
    )
