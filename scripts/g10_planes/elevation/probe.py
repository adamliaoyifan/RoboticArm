"""Offline D47 elevation diagnostic. No placement or motion decisions.

Each CSV row measures one 90/270 degree footprint in container XY. All
fractions divide by its full area, including unknown and conflicting cells.
Mass is the expected area fraction within 5 mm of the named horizontal
bottom (mm above floor), integrating each valid cell's normal distribution.
Conservative mass also excludes valid cells flagged free at the estimate
or occupied above it, and requires an occupied cell at the estimated height. These marginal means do not give a joint probability
of support, flatness, clearance or stability.
"""
import argparse
import csv
import json
import math
from collections import Counter
from pathlib import Path

import numpy as np
from scipy.special import ndtr


SHAPE_YX = (70, 65)
ORIGIN_XY_M = (-0.745, -0.985)
RESOLUTION_M = 0.01


def check_grid(origin, resolution):
    if (np.shape(origin) != (2,) or not np.allclose(origin, ORIGIN_XY_M, rtol=0, atol=1e-7)
            or not math.isclose(float(resolution), RESOLUTION_M, rel_tol=1e-7)):
        raise ValueError("expected the D47 grid origin and resolution")


def cell_metrics(grid):
    check_grid(grid["origin_xy_m"], grid["resolution_m"])
    valid, conflict, free, above = (grid[k] for k in ("valid", "conflict", "occ_free", "occ_above"))
    if any(a.shape != SHAPE_YX or a.dtype != bool for a in (valid, conflict, free, above)):
        raise ValueError("expected boolean masks on the D47 grid")
    at = grid["occ_at"]
    if at.shape != SHAPE_YX or not np.isin(at[valid], [0,1,2,3]).all():
        raise ValueError("missing occupancy evidence")
    mu, sigma = (np.asarray(grid[k], dtype=float) for k in ("mu_mm", "sigma_mm"))
    if mu.shape != SHAPE_YX or sigma.shape != SHAPE_YX or np.any(valid & conflict):
        raise ValueError("inconsistent elevation grid or conflicting valid cells")
    mu, sigma = mu[valid], sigma[valid]
    if not (np.isfinite(mu).all() and np.isfinite(sigma).all() and (sigma > 0).all()):
        raise ValueError("valid cells require finite heights and positive finite sigma")

    metrics = dict(valid_fraction=valid, conflict_fraction=conflict,
                   valid_occ_free_fraction=valid & free, valid_occ_above_fraction=valid & above)
    for bottom in (755, 760, 770):
        # Use the lower tail on either side of the mean to avoid subtracting two near-ones.
        distance = np.abs(mu - bottom)
        mass = np.zeros(SHAPE_YX)
        mass[valid] = ndtr((5 - distance) / sigma) - ndtr((-5 - distance) / sigma)
        metrics[f"mass_{bottom}"] = mass
        metrics[f"conservative_mass_{bottom}"] = mass * (at == 2) * ~(free | above)
    return metrics


def footprint_weights(center_xy, size_xy):
    """Exact rectangular cell intersections normalized by physical footprint area."""
    lengths = []
    for center, size, origin, count in zip(center_xy, size_xy, ORIGIN_XY_M, SHAPE_YX[::-1]):
        edges = origin + RESOLUTION_M * np.arange(count + 1)
        lo, hi = center - size / 2, center + size / 2
        if not (size > 0 and edges[0] - 1e-12 <= lo < hi <= edges[-1] + 1e-12):
            raise ValueError(f"invalid or out-of-bounds footprint {center_xy}, {size_xy}")
        overlap = np.minimum(edges[1:], hi) - np.maximum(edges[:-1], lo)
        lengths.append(np.maximum(0, overlap) / size)
    return np.outer(lengths[1], lengths[0])


def windows(records):
    pairs = {}
    for row in records:
        if row["name"] != "D47" or row["box"] not in ("A", "B"):
            continue
        identity = row["box"], row["key"]
        angle = row["angle"]
        pair = pairs.setdefault(identity, {})
        if angle not in (90, 270) or angle in pair:
            raise ValueError(f"invalid or duplicate heading for {identity}")
        check_grid(row["grid_origin_xy_container"], row["resolution_m"])
        heading = math.radians(angle)
        quaternion = [0, 0, math.sin(heading / 2), math.cos(heading / 2)]
        if (not math.isclose(row["heading_container_rad"], heading)
                or not np.allclose(row["quaternion_xyzw_container"], quaternion, rtol=0, atol=1e-9)):
            raise ValueError(f"inconsistent orientation for {identity}")
        pair[angle] = tuple(row[k] for k in ("center_container", "nominal_dimensions_wdh",
                                             "bottom_z_floor_relative_container_m", "footprint_area_m2"))

    if Counter(box for box, key in pairs) != {"A": 50, "B": 162}:
        raise ValueError("expected D47 A50 and B162 paired windows")
    for (box, key), pair in sorted(pairs.items()):
        if pair.get(90) != pair.get(270):
            raise ValueError(f"missing or mismatched headings for {box} {key}")
        (x, y, z), (w, d, h), bottom, area = pair[90]
        if not (np.isfinite([x, y, z, w, d, h, bottom, area]).all()
                and h > 0 and math.isclose(w * d, area)):
            raise ValueError(f"invalid physical geometry for {box} {key}")
        yield dict(box=box, key=key, x_m=x, y_m=y, area_m2=w * d), footprint_weights((x, y), (d, w))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("map", type=Path)
    parser.add_argument("fixed", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    with np.load(args.map, allow_pickle=False) as grid:
        if str(grid["schema"]) != "p3_elevation_v0" or float(grid["floor_z_m"]) != .530:
            raise ValueError("expected elevation v0 and the R1948 floor")
        metrics = cell_metrics(grid)
    rows = []
    with args.fixed.open() as records:
        for row, weights in windows(map(json.loads, records)):
            row.update({name: min(1.0, np.sum(weights * values)) for name, values in metrics.items()})
            rows.append(row)
    with args.output.open("x", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    main()
