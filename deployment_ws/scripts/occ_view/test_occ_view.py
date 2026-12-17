"""Axis order and native class codes. Expected numbers are literals, not the renderer."""

import json
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import occ_view as ov


def oracle(states, active):
    nz, ny, nx = states.shape
    occupied = free = unknown = 0
    kind = np.full((ny, nx), ov.COL_INACTIVE, np.uint8)
    values = {(x, y): set() for x in range(nx) for y in range(ny)}
    for z in range(nz):
        for y in range(ny):
            for x in range(nx):
                if not active[z, y, x]:
                    assert states[z, y, x] == 0
                    continue
                values[(x, y)].add(int(states[z, y, x]))
                code = int(states[z, y, x])
                if code == 2:
                    occupied += 1
                elif code == 1:
                    free += 1
                elif code == 0:
                    unknown += 1
                else:
                    raise AssertionError(code)
    for (x, y), seen in values.items():
        if not seen:
            kind[y, x] = ov.COL_INACTIVE
        elif 2 in seen:
            kind[y, x] = ov.COL_OCCUPIED
        elif 0 in seen:
            kind[y, x] = ov.COL_UNKNOWN
        else:
            kind[y, x] = ov.COL_FREE
    return occupied, free, unknown, kind


def test_cell_coordinates_are_literal_container_metres():
    origin = (-1.5, 0.25, 0.4)
    assert ov.cell_center(origin, 0.1, 4, 0, 2) == pytest.approx((-1.05, 0.30, 0.65))
    assert ov.cell_top_z(0.4, 0.1, 2) == pytest.approx(0.70)


def test_x_fastest_buffer_lands_on_z_y_x():
    nx, ny, nz = 5, 4, 6
    states = bytearray(nx * ny * nz)
    active = bytearray(nx * ny * nz)
    x, y, z = 4, 1, 2
    states[x + nx * (y + ny * z)] = 2
    active[x + nx * (y + ny * z)] = 1
    grid = np.frombuffer(bytes(states), dtype=np.uint8).reshape(nz, ny, nx)
    mask = np.frombuffer(bytes(active), dtype=np.uint8).reshape(nz, ny, nx).astype(bool)
    assert np.argwhere(grid == 2).tolist() == [[z, y, x]]
    assert grid.reshape(nx, ny, nz)[z, y, x] != 2
    snap = ov.snapshot_from_arrays(grid, mask, (-1.5, 0.25, 0.4), 0.1, 1.0)
    points = ov.occupied_surface_points(snap)
    assert len(points) == 1
    assert points[0].tolist() == pytest.approx([-1.05, 0.40, 0.70])


def test_classification_matches_independent_counts_and_keeps_mixed_columns():
    nz, ny, nx = 6, 4, 5
    states = np.zeros((nz, ny, nx), np.uint8)
    active = np.zeros((nz, ny, nx), bool)
    states[0, 0, 4] = 2
    active[0, 0, 4] = True
    states[2, 0, 4] = 0
    active[2, 0, 4] = True
    states[0, 3, 0] = 1
    active[0, 3, 0] = True
    states[5, 0, 0] = 0
    active[5, 0, 0] = True
    # (1, 2, 4) stays inactive. It must not become an unknown voxel or column.
    occupied, free, unknown, kind = oracle(states, active)
    snap = ov.snapshot_from_arrays(states, active, (0.0, 0.0, 0.0), 0.01, 0.06)
    counts = ov.summarize(snap)
    assert (occupied, free, unknown) == (1, 1, 2)
    assert counts["occupied_voxels"] == occupied
    assert counts["free_voxels"] == free
    assert counts["unknown_voxels"] == unknown
    assert counts["active_voxels"] == occupied + free + unknown
    assert np.array_equal(snap.column, kind)
    assert int(snap.column[0, 4]) == ov.COL_OCCUPIED
    assert int(snap.column[0, 0]) == ov.COL_UNKNOWN
    assert int(snap.column[3, 0]) == ov.COL_FREE
    assert int(snap.column[2, 1]) == ov.COL_INACTIVE
    assert counts["unknown_columns"] == 1
    assert counts["occupied_columns_with_unknown_voxels"] == 1
    assert counts["unknown_voxels_in_occupied_columns"] == 1


def test_isometric_pixels_follow_hand_computed_axes():
    layers = [
        (np.array([4]), np.array([0]), np.array([0]), ov.COLOR_OCCUPIED),
        (np.array([0]), np.array([3]), np.array([0]), ov.COLOR_FREE),
        (np.array([0]), np.array([0]), np.array([5]), ov.COLOR_UNKNOWN),
    ]
    raster = ov.rasterize(layers, scale=1)
    assert raster.sx0 == -3
    assert raster.sy0 == -10
    assert raster.image.shape == (15, 8, 3)
    assert np.array_equal(raster.image[14, 7], ov.COLOR_OCCUPIED)
    assert np.array_equal(raster.image[13, 0], ov.COLOR_FREE)
    assert np.array_equal(raster.image[0, 3], ov.COLOR_UNKNOWN)
    scaled = ov.rasterize(layers, scale=2)
    block = scaled.image[28:30, 14:16]
    assert np.all(np.all(block == ov.COLOR_OCCUPIED, axis=-1))
    assert np.array_equal(scaled.image[27, 14], ov.BACKGROUND)


def test_nearer_voxel_hides_the_far_one():
    # (1,1,1) and (0,0,0) share a screen pixel. ix+iy is larger at (1,1,1).
    raster = ov.rasterize([
        (np.array([0]), np.array([0]), np.array([0]), ov.COLOR_OCCUPIED),
        (np.array([1]), np.array([1]), np.array([1]), ov.COLOR_FREE),
    ], scale=1)
    assert raster.image.shape[:2] == (1, 1)
    assert np.array_equal(raster.image[0, 0], ov.COLOR_FREE)


def test_median_slice_avoids_the_densest_wall():
    states = np.zeros((1, 10, 10), np.uint8)
    active = np.zeros_like(states, dtype=bool)
    states[0, 1, :6] = 2
    active[0, 1, :6] = True
    states[0, 2, :6] = 2
    active[0, 2, :6] = True
    states[0, 9, :] = 2
    active[0, 9, :] = True
    occupied = active & (states == 2)
    assert int(occupied.sum(axis=(0, 2)).argmax()) == 9
    assert ov._median_index(occupied, 1) == 2


def test_slice_row_zero_is_the_high_axis():
    nz, ny, nx = 3, 2, 4
    states = np.zeros((nz, ny, nx), np.uint8)
    active = np.zeros_like(states, dtype=bool)
    states[2, 0, 3] = 2
    active[2, 0, 3] = True
    snap = ov.snapshot_from_arrays(states, active, (0.0, 0.0, 0.5), 0.1, 0.8)
    xy = ov.slice_colors(snap, "xy", 2)
    xz = ov.slice_colors(snap, "xz", 0)
    yz = ov.slice_colors(snap, "yz", 3)
    assert np.array_equal(xy[1, 3], ov.COLOR_OCCUPIED)
    assert not np.array_equal(xy[0, 3], ov.COLOR_OCCUPIED)
    assert np.array_equal(xz[0, 3], ov.COLOR_OCCUPIED)
    assert np.array_equal(yz[0, 0], ov.COLOR_OCCUPIED)


def _write_archive(root):
    case = root / "case"
    native = root / "native"
    case.mkdir()
    native.mkdir()
    nx, ny, nz = 2, 2, 3
    states = np.zeros((nz, ny, nx), np.uint8)
    active = np.zeros((nz, ny, nx), bool)
    states[0, 0, 0] = 2
    active[0, 0, 0] = True
    active[1, 0, 0] = True
    states[0, 0, 1] = 1
    active[0, 0, 1] = True
    states[1, 0, 1] = 1
    active[1, 0, 1] = True
    active[0, 1, 0] = True
    states[2, 1, 1] = 1
    active[2, 1, 1] = True
    native_bytes = states.copy()
    native_bytes[~active] = 3
    states.tofile(case / "states.bin")
    active.astype(np.uint8).tofile(case / "active.bin")
    native_bytes.tofile(native / "native.bin")
    origin = [-0.2, 0.3, 0.5]
    surface = {
        "origin_xy_container": origin[:2],
        "floor_z_container": origin[2],
        "ceiling_z_container": 0.79,
        "resolution_m": 0.1,
        "map_revision": 7,
        "content_digest": "abc",
        "state": [["occupied", "unknown"], ["free", "free"]],
        "surface_z_container": [[0.6, None], [0.5, 0.5]],
    }
    source = {
        "map_revision": 7,
        "content_sha256": "abc",
        "geometry_hash": "def",
        "observed_revision": 5,
        "scene_revision": "case-scene",
    }
    native_source = dict(source, observed_revision=9, scene_revision="native-scene")
    (case / "surface.json").write_text(json.dumps(surface), encoding="utf-8")
    (case / "source.json").write_text(json.dumps(source), encoding="utf-8")
    (case / "volume.json").write_text(json.dumps({
        "dimensions_xyz": [nx, ny, nz],
        "origin_container": origin,
        "resolution_m": 0.1,
    }), encoding="utf-8")
    (native / "source.json").write_text(json.dumps(native_source), encoding="utf-8")
    (native / "identity.yaml").write_text(
        "map_revision: 7\ngeometry_hash: def\nxyz: [2, 2, 3]\n",
        encoding="utf-8",
    )
    state = np.empty((ny, nx), dtype="U16")
    height = np.full((ny, nx), np.nan)
    state[0, 0] = "occupied"
    state[0, 1] = "free"
    state[1, 0] = "unknown"
    state[1, 1] = "free"
    height[0, 0] = 0.1
    np.savez(native / "projection.npz", state=state, height=height)
    rows = ["x,y,active,known,occupied,top_z"]
    rows += ["0,0,2,1,1,0.6", "1,0,2,2,0,0", "0,1,1,0,0,0", "1,1,1,1,0,0"]
    (native / "columns.csv").write_text("\n".join(rows) + "\n", encoding="utf-8")
    return case, native


def test_native_archive_codes_and_column_counts(tmp_path):
    case, native = _write_archive(tmp_path)
    snap = ov.load_case(case)
    details = ov.cross_check(snap, native, (1, 2, 1), 7)
    assert details["native_source_bookkeeping_equal"]["observed_revision"] is False
    assert details["counts"]["inactive_voxels"] == 6
    assert details["counts"]["unknown_voxels_in_occupied_columns"] == 1
    with pytest.raises(ov.ViewCheckError):
        ov.cross_check(snap, native, (9, 9, 9), 7)


def test_missing_input_is_not_evaluated(tmp_path):
    code = ov.main(["--case", str(tmp_path / "missing"), "--native", str(tmp_path / "missing"), "--out", str(tmp_path / "out")])
    payload = json.loads((tmp_path / "out" / "check.json").read_text(encoding="utf-8"))
    assert code == 2
    assert payload["status"] == "not_evaluated"


def test_review_png_keeps_exact_class_colors(tmp_path):
    case, _native = _write_archive(tmp_path)
    snap = ov.load_case(case)
    written = ov.write_review(snap, tmp_path / "png")
    from PIL import Image
    overview = np.asarray(Image.open(written["overview"]["path"]))
    assert written["overview"]["width"] >= 1600
    assert written["overview"]["height"] >= 1000
    for color in (ov.COLOR_OCCUPIED, ov.COLOR_FREE, ov.COLOR_UNKNOWN, ov.COLOR_INACTIVE):
        assert np.any(np.all(overview == color, axis=-1))
    points = ov.occupied_surface_points(snap)
    assert len(points) == 1
    assert points[0, 2] == pytest.approx(0.6)
    assert points[0, 2] != pytest.approx(snap.ceiling)
