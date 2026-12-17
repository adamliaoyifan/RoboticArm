"""Offline views of one native occupancy volume.

Byte layout and class codes are the owner contract, checked against the
archived native export rather than inferred from the picture:

- states.bin is uint8, x-fastest, index ``x + nx * (y + ny * z)``
  (``CargoVolumeMapper._index``, ``CellBlock.cell``). Shape is ``(nz, ny, nx)``.
- Active states are 0 unknown, 1 free, 2 occupied
  (``cargo_volume_mapper`` / ``voxel_log_odds``).
- Inactive cells are state 0 in states.bin and 0 in active.bin. The native
  archive keeps the pre-normalization code 3 (``observer`` snapshot packing).
  An inactive cell is not an unknown voxel.
- A column is occupied if any active voxel is occupied, else unknown if any
  active voxel is unknown, else free if any voxel is active, else inactive.
  That is ``column_summary`` for every column that has an active cell.
- Cell ``(ix, iy, iz)`` fills
  ``[origin + index * resolution, origin + (index + 1) * resolution)``.
  The origin is ``(origin_xy_container, floor_z_container)``. The occupied
  top face ``origin_z + (iz + 1) * resolution`` is the measured surface, not
  a bounding box.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import os
import platform
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np

UNKNOWN = 0
FREE = 1
OCCUPIED = 2
INACTIVE_NATIVE = 3
COL_UNKNOWN = 0
COL_FREE = 1
COL_OCCUPIED = 2
COL_INACTIVE = 3
COL_NAME = {
    COL_UNKNOWN: "unknown",
    COL_FREE: "free",
    COL_OCCUPIED: "occupied",
    COL_INACTIVE: "inactive",
}
COLOR_OCCUPIED = np.array([214, 39, 40], np.uint8)
COLOR_FREE = np.array([31, 119, 180], np.uint8)
COLOR_UNKNOWN = np.array([214, 148, 0], np.uint8)
COLOR_INACTIVE = np.array([70, 70, 70], np.uint8)
COLOR_MIXED = np.array([150, 40, 130], np.uint8)
BACKGROUND = np.array([245, 245, 242], np.uint8)
EXPECTED_COLUMNS = (11309, 4002, 14042)
EXPECTED_REVISION = 1948
MIN_PNG = (1600, 1000)
FONT_PATH = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
FONT_BOLD = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"


class ViewCheckError(Exception):
    def __init__(self, problems, details):
        super().__init__("; ".join(problems))
        self.problems = problems
        self.details = details


@dataclass
class Raster:
    image: np.ndarray
    sx0: int
    sy0: int
    scale: int


@dataclass
class Snapshot:
    states: np.ndarray
    active: np.ndarray
    origin: tuple
    resolution: float
    ceiling: float
    column: np.ndarray
    top: np.ndarray
    source: dict
    surface_floor: float

    @property
    def nz(self):
        return int(self.states.shape[0])

    @property
    def ny(self):
        return int(self.states.shape[1])

    @property
    def nx(self):
        return int(self.states.shape[2])

    @property
    def occupied(self):
        return self.active & (self.states == OCCUPIED)

    @property
    def free(self):
        return self.active & (self.states == FREE)

    @property
    def unknown(self):
        return self.active & (self.states == UNKNOWN)

    @property
    def inactive(self):
        return ~self.active


def cell_center(origin, resolution, ix, iy, iz):
    ox, oy, oz = origin
    step = float(resolution)
    return (
        float(ox) + (int(ix) + 0.5) * step,
        float(oy) + (int(iy) + 0.5) * step,
        float(oz) + (int(iz) + 0.5) * step,
    )


def cell_top_z(origin_z, resolution, iz):
    return float(origin_z) + (int(iz) + 1) * float(resolution)


def column_classes(states, active):
    """Return ``(ny, nx)`` class codes and occupied top indices."""
    occupied = active & (states == OCCUPIED)
    unknown = active & (states == UNKNOWN)
    has_occupied = occupied.any(axis=0)
    has_unknown = unknown.any(axis=0)
    has_active = active.any(axis=0)
    kind = np.full(has_occupied.shape, COL_INACTIVE, np.uint8)
    kind[has_active & ~has_occupied & ~has_unknown] = COL_FREE
    kind[has_unknown & ~has_occupied] = COL_UNKNOWN
    kind[has_occupied] = COL_OCCUPIED
    top = np.zeros(has_occupied.shape, np.int32)
    if np.any(has_occupied):
        top_index = states.shape[0] - 1 - occupied[::-1].argmax(axis=0)
        top[has_occupied] = top_index[has_occupied]
    return kind, top


def snapshot_from_arrays(states, active, origin, resolution, ceiling, source=None):
    states = np.asarray(states, dtype=np.uint8)
    active = np.asarray(active, dtype=bool)
    if states.shape != active.shape or states.ndim != 3:
        raise ViewCheckError(["states and active shapes differ"], {})
    if np.any(~np.isin(states, (UNKNOWN, FREE, OCCUPIED))):
        raise ViewCheckError(["states.bin has a code other than 0, 1, or 2"], {})
    if np.any(states[~active] != UNKNOWN):
        raise ViewCheckError(["inactive cell has a non-zero state"], {})
    kind, top = column_classes(states, active)
    return Snapshot(
        states=states,
        active=active,
        origin=tuple(float(v) for v in origin),
        resolution=float(resolution),
        ceiling=float(ceiling),
        column=kind,
        top=top,
        source={} if source is None else dict(source),
        surface_floor=float(origin[2]),
    )


def _read_json(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def _flat_yaml(path):
    values = {}
    for raw in Path(path).read_text(encoding="utf-8").splitlines():
        line = raw.strip()
        if not line or line.startswith("#") or ":" not in line:
            continue
        key, value = line.split(":", 1)
        values[key.strip()] = value.strip()
    return values


def _as_int_list(text):
    return [int(v) for v in json.loads(text)]


def load_case(case_dir):
    case_dir = Path(case_dir)
    required = ("states.bin", "active.bin", "surface.json", "source.json", "volume.json")
    missing = [name for name in required if not (case_dir / name).is_file()]
    if missing:
        raise FileNotFoundError("missing " + ", ".join(missing))
    volume = _read_json(case_dir / "volume.json")
    surface = _read_json(case_dir / "surface.json")
    source = _read_json(case_dir / "source.json")
    dims = tuple(int(v) for v in volume["dimensions_xyz"])
    nx, ny, nz = dims
    count = nx * ny * nz
    states = np.fromfile(case_dir / "states.bin", dtype=np.uint8)
    active = np.fromfile(case_dir / "active.bin", dtype=np.uint8)
    if states.size != count or active.size != count:
        raise ViewCheckError(
            [f"volume bytes {states.size}/{active.size} != {nx}*{ny}*{nz}"],
            {"dimensions_xyz": dims},
        )
    if np.any(~np.isin(active, (0, 1))):
        raise ViewCheckError(["active.bin is not 0/1"], {})
    origin = (
        float(surface["origin_xy_container"][0]),
        float(surface["origin_xy_container"][1]),
        float(surface["floor_z_container"]),
    )
    volume_origin = tuple(float(v) for v in volume["origin_container"])
    if origin != volume_origin:
        raise ViewCheckError(
            [f"surface origin {origin} != volume origin {volume_origin}"],
            {},
        )
    resolution = float(volume["resolution_m"])
    if float(surface["resolution_m"]) != resolution:
        raise ViewCheckError(["surface and volume resolution differ"], {})
    ceiling = float(surface["ceiling_z_container"])
    snap = snapshot_from_arrays(
        states.reshape(nz, ny, nx),
        active.reshape(nz, ny, nx).astype(bool),
        origin,
        resolution,
        ceiling,
        source,
    )
    snap.surface_floor = float(surface["floor_z_container"])
    snap.surface = surface
    snap.volume = volume
    return snap


def _first_mismatch(actual, expected):
    mismatch = np.argwhere(actual != expected)
    if len(mismatch) == 0:
        return "ok"
    i = tuple(int(v) for v in mismatch[0])
    return f"{len(mismatch)} cells, first {i}: got {actual[i]!r} expected {expected[i]!r}"


def cross_check(snap, native_dir, expected_columns, expected_revision):
    native_dir = Path(native_dir)
    required = ("native.bin", "projection.npz", "columns.csv", "source.json", "identity.yaml")
    missing = [name for name in required if not (native_dir / name).is_file()]
    if missing:
        raise FileNotFoundError("missing native " + ", ".join(missing))
    problems = []
    nx, ny, nz = snap.nx, snap.ny, snap.nz
    native = np.fromfile(native_dir / "native.bin", dtype=np.uint8)
    if native.size != snap.states.size:
        problems.append(f"native.bin length {native.size}")
        native_grid = None
    else:
        native_grid = native.reshape(nz, ny, nx)
        expected_native = snap.states.copy()
        expected_native[~snap.active] = INACTIVE_NATIVE
        if not np.array_equal(native_grid, expected_native):
            problems.append("native.bin != states with inactive code 3; " + _first_mismatch(native_grid, expected_native))
        if not np.array_equal(native_grid[snap.active], snap.states[snap.active]):
            problems.append("native active codes differ from states.bin")
    identity = _flat_yaml(native_dir / "identity.yaml")
    native_source = _read_json(native_dir / "source.json")
    xyz = _as_int_list(identity.get("xyz", "[]"))
    if xyz != [nx, ny, nz]:
        problems.append(f"identity xyz {xyz} != {[nx, ny, nz]}")
    revision = int(snap.source["map_revision"])
    if revision != int(expected_revision) or int(native_source["map_revision"]) != int(expected_revision):
        problems.append(f"map_revision case {revision} native {native_source['map_revision']}")
    if identity.get("map_revision") != str(int(expected_revision)):
        problems.append(f"identity map_revision {identity.get('map_revision')}")
    if snap.source.get("content_sha256") != native_source.get("content_sha256"):
        problems.append("content_sha256 differs from native source")
    if snap.source.get("geometry_hash") != native_source.get("geometry_hash"):
        problems.append("geometry_hash differs from native source")
    if identity.get("geometry_hash") != snap.source.get("geometry_hash"):
        problems.append("identity geometry_hash differs")
    surface = snap.surface
    if surface.get("content_digest") != snap.source.get("content_sha256"):
        problems.append("surface content_digest != source content_sha256")
    if int(surface.get("map_revision")) != revision:
        problems.append("surface map_revision differs")
    expected_nz = math.ceil((snap.ceiling - snap.origin[2]) / snap.resolution - 1e-12)
    if expected_nz != nz:
        problems.append(f"ceiling span ceil {expected_nz} != nz {nz}")
    names = np.array([[COL_NAME[int(snap.column[y, x])] for x in range(nx)] for y in range(ny)], dtype=object)
    # names is (ny, nx). surface state is (nx, ny).
    surface_state = np.array(surface["state"], dtype=object)
    if surface_state.shape != (nx, ny):
        problems.append(f"surface state shape {surface_state.shape}")
    elif not np.array_equal(surface_state.T, names):
        problems.append("surface column class; " + _first_mismatch(surface_state.T, names))
    projection = np.load(native_dir / "projection.npz")
    projected = np.array(projection["state"])
    if projected.shape != (ny, nx):
        problems.append(f"projection state shape {projected.shape}")
    elif not np.array_equal(projected, names.astype(projected.dtype)):
        problems.append("projection column class; " + _first_mismatch(projected, names.astype(projected.dtype)))
    height = np.full((ny, nx), np.nan, np.float64)
    occupied_column = snap.column == COL_OCCUPIED
    height[occupied_column] = (snap.top[occupied_column] + 1) * snap.resolution
    projected_height = np.array(projection["height"], dtype=np.float64)
    if projected_height.shape != height.shape:
        problems.append(f"projection height shape {projected_height.shape}")
    else:
        finite = np.isfinite(projected_height)
        if not np.array_equal(finite, occupied_column):
            problems.append("projection height finite mask != occupied columns")
        elif not np.allclose(projected_height[finite], height[finite], atol=1e-9, rtol=0):
            problems.append("projection height != (top+1)*resolution")
    surface_z = surface["surface_z_container"]
    z_mismatch = 0
    for x in range(nx):
        for y in range(ny):
            value = surface_z[x][y]
            kind = int(snap.column[y, x])
            if kind == COL_UNKNOWN or kind == COL_INACTIVE:
                if value is not None:
                    z_mismatch += 1
            else:
                expected_z = snap.origin[2] + (float(snap.top[y, x] + 1) * snap.resolution if kind == COL_OCCUPIED else 0.0)
                if value is None or abs(float(value) - expected_z) > 1e-9:
                    z_mismatch += 1
    if z_mismatch:
        problems.append(f"surface_z mismatches {z_mismatch}")
    csv_active = np.full((ny, nx), -1, np.int32)
    csv_known = np.full((ny, nx), -1, np.int32)
    csv_flag = np.full((ny, nx), -1, np.int32)
    csv_top = np.full((ny, nx), np.nan, np.float64)
    with (native_dir / "columns.csv").open(encoding="utf-8", newline="") as handle:
        for row in csv.DictReader(handle):
            x = int(row["x"])
            y = int(row["y"])
            if not (0 <= x < nx and 0 <= y < ny) or csv_flag[y, x] != -1:
                problems.append(f"bad columns.csv index {(x, y)}")
                break
            csv_active[y, x] = int(row["active"])
            csv_known[y, x] = int(row["known"])
            csv_flag[y, x] = int(row["occupied"])
            csv_top[y, x] = float(row["top_z"])
    if np.any(csv_flag < 0):
        problems.append("columns.csv does not cover every column")
    else:
        active_count = snap.active.sum(axis=0).astype(np.int32)
        known_count = ((snap.states != UNKNOWN) & snap.active).sum(axis=0).astype(np.int32)
        if not np.array_equal(csv_active, active_count):
            problems.append("columns.csv active counts; " + _first_mismatch(csv_active, active_count))
        if not np.array_equal(csv_known, known_count):
            problems.append("columns.csv known counts; " + _first_mismatch(csv_known, known_count))
        flag = occupied_column.astype(np.int32)
        if not np.array_equal(csv_flag, flag):
            problems.append("columns.csv occupied flag; " + _first_mismatch(csv_flag, flag))
        expect_top = np.zeros((ny, nx), np.float64)
        expect_top[occupied_column] = snap.origin[2] + (snap.top[occupied_column] + 1) * snap.resolution
        if not np.allclose(csv_top, expect_top, atol=1e-6, rtol=0):
            problems.append("columns.csv top_z; non-occupied must be 0 and occupied must be the top face")
    counts = summarize(snap)
    got = (counts["occupied_columns"], counts["free_columns"], counts["unknown_columns"])
    if tuple(got) != tuple(int(v) for v in expected_columns):
        problems.append(f"column counts {got} != {tuple(expected_columns)}")
    if counts["active_voxels"] != counts["occupied_voxels"] + counts["free_voxels"] + counts["unknown_voxels"]:
        problems.append("active voxels are not partitioned once")
    if counts["inactive_voxels"] + counts["active_voxels"] != nx * ny * nz:
        problems.append("inactive plus active != volume")
    same_bookkeeping = {
        key: snap.source.get(key) == native_source.get(key)
        for key in ("scene_revision", "observed_revision", "validity_generation", "last_integrated_stamp_ns")
    }
    details = {
        "counts": counts,
        "column_counts": {"occupied": got[0], "free": got[1], "unknown": got[2]},
        "native_source_bookkeeping_equal": same_bookkeeping,
        "content_sha256": snap.source.get("content_sha256"),
        "geometry_hash": snap.source.get("geometry_hash"),
        "map_revision": revision,
        "origin_m": list(snap.origin),
        "ceiling_z_m": snap.ceiling,
        "resolution_m": snap.resolution,
        "dimensions_xyz": [nx, ny, nz],
    }
    if problems:
        raise ViewCheckError(problems, details)
    return details


def summarize(snap):
    column = snap.column
    unknown = snap.unknown
    unknown_column = column == COL_UNKNOWN
    mixed = (column == COL_OCCUPIED) & unknown.any(axis=0)
    return {
        "occupied_voxels": int(snap.occupied.sum()),
        "free_voxels": int(snap.free.sum()),
        "unknown_voxels": int(unknown.sum()),
        "inactive_voxels": int(snap.inactive.sum()),
        "active_voxels": int(snap.active.sum()),
        "occupied_columns": int((column == COL_OCCUPIED).sum()),
        "free_columns": int((column == COL_FREE).sum()),
        "unknown_columns": int(unknown_column.sum()),
        "inactive_columns": int((column == COL_INACTIVE).sum()),
        "unknown_voxels_in_unknown_columns": int(unknown[:, unknown_column].sum()),
        "unknown_voxels_in_occupied_columns": int(unknown[:, mixed].sum()),
        "occupied_columns_with_unknown_voxels": int(mixed.sum()),
        "columns": int(column.size),
    }


def occupied_surface_points(snap):
    """Measured occupied top faces. Free and unknown columns contribute none."""
    yy, xx = np.nonzero(snap.column == COL_OCCUPIED)
    zz = snap.top[yy, xx]
    ox, oy, oz = snap.origin
    step = snap.resolution
    return np.column_stack((
        ox + (xx + 0.5) * step,
        oy + (yy + 0.5) * step,
        oz + (zz + 1) * step,
    ))


def index_extent(mask):
    zz, yy, xx = np.nonzero(mask)
    if len(xx) == 0:
        return None
    return {
        "count": int(len(xx)),
        "x": (int(xx.min()), int(xx.max())),
        "y": (int(yy.min()), int(yy.max())),
        "z": (int(zz.min()), int(zz.max())),
    }


def extent_meters(snap, extent):
    if extent is None:
        return None
    ranges = {}
    for axis, key in enumerate(("x", "y", "z")):
        lo, hi = extent[key]
        ranges[key] = (
            round(snap.origin[axis] + (lo + 0.5) * snap.resolution, 6),
            round(snap.origin[axis] + (hi + 0.5) * snap.resolution, 6),
        )
    return ranges


def rasterize(layers, scale=1):
    """Orthographic voxels. Screen x = ix-iy, screen y = ix+iy-2*iz, nearer = larger ix+iy.

    Upscaling repeats whole pixels. Points are not interpolated.
    """
    xs, ys, zs, cs = [], [], [], []
    for xx, yy, zz, color in layers:
        xx = np.asarray(xx)
        if len(xx) == 0:
            continue
        xs.append(np.asarray(xx, dtype=np.int32))
        ys.append(np.asarray(yy, dtype=np.int32))
        zs.append(np.asarray(zz, dtype=np.int32))
        color = np.asarray(color, dtype=np.uint8)
        if color.shape == (3,):
            cs.append(np.repeat(color.reshape(1, 3), len(xx), axis=0))
        else:
            cs.append(color.reshape(-1, 3))
    scale = int(scale)
    if not xs:
        image = np.empty((scale, scale, 3), np.uint8)
        image[:] = BACKGROUND
        return Raster(image, 0, 0, scale)
    xx = np.concatenate(xs)
    yy = np.concatenate(ys)
    zz = np.concatenate(zs)
    color = np.concatenate(cs)
    sx = xx - yy
    sy = xx + yy - 2 * zz
    depth = xx + yy
    sx0 = int(sx.min())
    sy0 = int(sy.min())
    sx = sx - sx0
    sy = sy - sy0
    image = np.empty((int(sy.max()) + 1, int(sx.max()) + 1, 3), np.uint8)
    image[:] = BACKGROUND
    order = np.argsort(depth, kind="stable")
    image[sy[order], sx[order]] = color[order]
    if scale != 1:
        image = np.repeat(np.repeat(image, scale, axis=0), scale, axis=1)
    return Raster(image, sx0, sy0, scale)


def _points(mask):
    zz, yy, xx = np.nonzero(mask)
    return xx, yy, zz


def _height_colors(zz, z_min, z_max):
    span = max(1, int(z_max) - int(z_min))
    tone = (zz.astype(np.float64) - int(z_min)) / span
    rgb = np.empty((len(zz), 3), np.uint8)
    rgb[:, 0] = 90 + tone * 165
    rgb[:, 1] = tone * 210
    rgb[:, 2] = 48 + (1.0 - tone) * 20
    return rgb


def paint_mask(mask, color, scale):
    return rasterize([(_points(mask) + (color,))], scale=scale)


def paint_occupied(mask, scale):
    xx, yy, zz = _points(mask)
    if len(zz) == 0:
        return rasterize([], scale=scale)
    return rasterize([(xx, yy, zz, _height_colors(zz, int(zz.min()), int(zz.max())))], scale=scale)


def paint_states(snap, selector, scale):
    layers = []
    for mask, color in (
        (snap.inactive, COLOR_INACTIVE),
        (snap.free, COLOR_FREE),
        (snap.unknown, COLOR_UNKNOWN),
        (snap.occupied, COLOR_OCCUPIED),
    ):
        chosen = mask if selector is None else mask & selector
        layers.append((_points(chosen) + (color,)))
    return rasterize(layers, scale=scale)


def _font(size, bold=False):
    from PIL import ImageFont
    path = FONT_BOLD if bold and os.path.isfile(FONT_BOLD) else FONT_PATH
    if os.path.isfile(path):
        return ImageFont.truetype(path, size)
    return ImageFont.load_default()


def _wrap(text, font, width):
    words = text.split()
    lines, current = [], ""
    for word in words:
        trial = word if not current else current + " " + word
        try:
            fits = font.getlength(trial) <= width
        except Exception:
            fits = len(trial) < 100
        if fits:
            current = trial
        else:
            if current:
                lines.append(current)
            current = word
    if current:
        lines.append(current)
    return lines or [""]


def _banner(lines, width, size=28):
    from PIL import Image, ImageDraw
    font = _font(size, bold=True)
    body = _font(size - 6)
    wrapped = []
    for index, line in enumerate(lines):
        face = font if index == 0 else body
        wrapped.extend((face, piece) for piece in _wrap(line, face, width - 36))
    height = 16 + sum(face.size + 8 for face, _ in wrapped)
    image = Image.new("RGB", (width, height), tuple(int(v) for v in BACKGROUND))
    draw = ImageDraw.Draw(image)
    y = 10
    for face, piece in wrapped:
        draw.text((18, y), piece, fill=(20, 20, 20), font=face)
        y += face.size + 8
    return image


def _swatch_legend(items, width):
    from PIL import Image, ImageDraw
    font = _font(22)
    height = 16 + 34 * len(items)
    image = Image.new("RGB", (width, height), tuple(int(v) for v in BACKGROUND))
    draw = ImageDraw.Draw(image)
    for index, (color, label) in enumerate(items):
        y = 12 + index * 34
        draw.rectangle((18, y, 48, y + 22), fill=tuple(int(v) for v in color))
        draw.text((60, y - 2), label, fill=(20, 20, 20), font=font)
    return image


def _hstack(images, gap=12):
    from PIL import Image
    height = max(image.height for image in images)
    width = sum(image.width for image in images) + gap * (len(images) - 1)
    canvas = Image.new("RGB", (width, height), tuple(int(v) for v in BACKGROUND))
    x = 0
    for image in images:
        canvas.paste(image, (x, (height - image.height) // 2))
        x += image.width + gap
    return canvas


def _vstack(images, gap=12):
    from PIL import Image
    width = max(image.width for image in images)
    height = sum(image.height for image in images) + gap * (len(images) - 1)
    canvas = Image.new("RGB", (width, height), tuple(int(v) for v in BACKGROUND))
    y = 0
    for image in images:
        canvas.paste(image, ((width - image.width) // 2, y))
        y += image.height + gap
    return canvas


def _pil(array):
    from PIL import Image
    return Image.fromarray(np.ascontiguousarray(array), "RGB")


def _ensure_min(image):
    from PIL import Image
    width = max(image.width, MIN_PNG[0])
    height = max(image.height, MIN_PNG[1])
    if (image.width, image.height) == (width, height):
        return image
    canvas = Image.new("RGB", (width, height), tuple(int(v) for v in BACKGROUND))
    canvas.paste(image, (0, 0))
    return canvas


def _save(image, path):
    image = _ensure_min(image)
    path = Path(path)
    image.save(path, format="PNG")
    return image.size


def _caption(text, width):
    return _banner([text], width, size=26)


def _frame_map(color_yx, snap, title):
    """``color_yx`` is ``(ny, nx, 3)`` with y along axis 0. Row 0 of the picture is max Y."""
    scale = 6
    flipped = color_yx[::-1]
    picture = np.repeat(np.repeat(flipped, scale, axis=0), scale, axis=1)
    base = _pil(picture)
    from PIL import Image, ImageDraw
    margin_left, margin_bottom, margin_top = 150, 70, 8
    canvas = Image.new(
        "RGB",
        (base.width + margin_left + 16, base.height + margin_bottom + margin_top),
        tuple(int(v) for v in BACKGROUND),
    )
    canvas.paste(base, (margin_left, margin_top))
    draw = ImageDraw.Draw(canvas)
    font = _font(18)
    ox, oy, _ = snap.origin
    step = snap.resolution
    nx, ny = snap.nx, snap.ny
    tick = max(1, int(round(0.5 / step)))
    for ix in range(0, nx + 1, tick):
        x = margin_left + ix * scale
        draw.line((x, margin_top + base.height, x, margin_top + base.height + 8), fill=(0, 0, 0))
        draw.text((x - 30, margin_top + base.height + 12), f"{ox + ix * step:.2f}", fill=(0, 0, 0), font=font)
    for iy in range(0, ny + 1, tick):
        # iy = 0 is the bottom of the picture.
        y = margin_top + (ny - iy) * scale
        draw.line((margin_left - 8, y, margin_left, y), fill=(0, 0, 0))
        draw.text((8, y - 12), f"{oy + iy * step:.2f}", fill=(0, 0, 0), font=font)
    draw.text((margin_left, canvas.height - 28), "X container (m)", fill=(0, 0, 0), font=font)
    titled = _vstack((_caption(title, canvas.width), canvas), gap=4)
    return titled


def _binary_map(mask_yx, color):
    image = np.empty(mask_yx.shape + (3,), np.uint8)
    image[:] = (255, 255, 255)
    image[mask_yx] = color
    return image


def _class_map(snap):
    image = np.empty((snap.ny, snap.nx, 3), np.uint8)
    image[:] = (255, 255, 255)
    mixed = (snap.column == COL_OCCUPIED) & snap.unknown.any(axis=0)
    image[snap.column == COL_FREE] = COLOR_FREE
    image[snap.column == COL_UNKNOWN] = COLOR_UNKNOWN
    image[(snap.column == COL_OCCUPIED) & ~mixed] = COLOR_OCCUPIED
    image[mixed] = COLOR_MIXED
    image[snap.column == COL_INACTIVE] = COLOR_INACTIVE
    return image


def _slice_code(snap):
    code = np.zeros(snap.states.shape, np.uint8)
    code[snap.free] = 1
    code[snap.occupied] = 2
    code[snap.unknown] = 3
    return code


def _colorize_code(code):
    palette = np.array([COLOR_INACTIVE, COLOR_FREE, COLOR_OCCUPIED, COLOR_UNKNOWN], np.uint8)
    return palette[code]


def _median_index(mask, axis):
    """Index of the median occupied-or-selected voxel, so a slice cuts the body."""
    coords = np.nonzero(mask)[axis]
    if len(coords) == 0:
        return 0
    return int(np.median(coords))


def slice_colors(snap, plane, index):
    """Cell colors for one plane. Row 0 is the high vertical index; column 0 is index 0."""
    code = _slice_code(snap)
    if plane == "xy":
        return _colorize_code(code[index][::-1])
    if plane == "xz":
        return _colorize_code(code[::-1, index, :])
    if plane == "yz":
        return _colorize_code(code[::-1, :, index])
    raise ValueError(plane)


def _slice_panel(snap, plane, index, title):
    """Exact cell colors. Horizontal axis is X or Y; vertical axis increases upward."""
    color = slice_colors(snap, plane, index)
    if plane == "xy":
        horizontal, vertical = snap.nx, snap.ny
        x0, y0 = snap.origin[0], snap.origin[1]
    elif plane == "xz":
        horizontal, vertical = snap.nx, snap.nz
        x0, y0 = snap.origin[0], snap.origin[2]
    else:
        horizontal, vertical = snap.ny, snap.nz
        x0, y0 = snap.origin[1], snap.origin[2]
    scale = 4
    picture = np.repeat(np.repeat(color, scale, 0), scale, 1)
    base = _pil(picture)
    from PIL import Image, ImageDraw
    margin_left, margin_bottom = 150, 64
    canvas = Image.new(
        "RGB",
        (base.width + margin_left + 12, base.height + margin_bottom),
        tuple(int(v) for v in BACKGROUND),
    )
    canvas.paste(base, (margin_left, 0))
    draw = ImageDraw.Draw(canvas)
    font = _font(16)
    step = snap.resolution
    tick = max(1, int(round(0.5 / step)))
    for ix in range(0, horizontal + 1, tick):
        x = margin_left + ix * scale
        draw.line((x, base.height, x, base.height + 8), fill=(0, 0, 0))
        draw.text((x - 28, base.height + 12), f"{x0 + ix * step:.2f}", fill=(0, 0, 0), font=font)
    for iy in range(0, vertical + 1, tick):
        y = (vertical - iy) * scale
        draw.line((margin_left - 8, y, margin_left, y), fill=(0, 0, 0))
        draw.text((6, max(0, y - 10)), f"{y0 + iy * step:.2f}", fill=(0, 0, 0), font=font)
    return _vstack((_caption(title, canvas.width), canvas), gap=4)


def _range_line(snap, mask, label):
    extent = index_extent(mask)
    meters = extent_meters(snap, extent)
    if extent is None:
        return f"{label}: none"
    return (
        f"{label}: {extent['count']} voxels, index x {extent['x'][0]}–{extent['x'][1]}, "
        f"y {extent['y'][0]}–{extent['y'][1]}, z {extent['z'][0]}–{extent['z'][1]}; "
        f"centers m x {meters['x'][0]}–{meters['x'][1]}, "
        f"y {meters['y'][0]}–{meters['y'][1]}, z {meters['z'][0]}–{meters['z'][1]}"
    )


def _grid_line(snap):
    ox, oy, oz = snap.origin
    step = snap.resolution
    return (
        f"Grid XYZ {snap.nx}×{snap.ny}×{snap.nz} at {step * 1000:.0f} mm. "
        f"Container bounds x {ox:.3f}–{ox + snap.nx * step:.3f} m, "
        f"y {oy:.3f}–{oy + snap.ny * step:.3f} m, "
        f"floor z {oz:.3f} m, ceiling {snap.ceiling:.3f} m. "
        "Screen of the voxel view: x = ix−iy, y = ix+iy−2·iz, nearer = larger ix+iy. No interpolation."
    )


def render_metric_surface(snap, path, size=(1100, 900)):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    points = occupied_surface_points(snap)
    fig = plt.figure(figsize=(size[0] / 100, size[1] / 100), dpi=100)
    ax = fig.add_subplot(111, projection="3d")
    if len(points):
        order = np.argsort(points[:, 2])
        drawn = points[order]
        ax.scatter(
            drawn[:, 0], drawn[:, 1], drawn[:, 2],
            c=drawn[:, 2], cmap="plasma", s=4, depthshade=False, linewidths=0, marker="s",
        )
    ox, oy, oz = snap.origin
    step = snap.resolution
    ax.set_xlim(ox, ox + snap.nx * step)
    ax.set_ylim(oy, oy + snap.ny * step)
    ax.set_zlim(oz, oz + snap.nz * step)
    ax.set_box_aspect((snap.nx * step, snap.ny * step, snap.nz * step))
    ax.set_xlabel("X container (m)")
    ax.set_ylabel("Y container (m)")
    ax.set_zlabel("Z container (m)")
    ax.set_title("Occupied top faces only. Axis box is the grid limit, not a measured surface.")
    ax.view_init(elev=58, azim=-58)
    ax.set_proj_type("ortho")
    for axis in (ax.xaxis, ax.yaxis, ax.zaxis):
        axis.pane.fill = False
    fig.tight_layout()
    fig.savefig(path, dpi=100)
    plt.close(fig)


def _inactive_map(snap):
    count = snap.inactive.sum(axis=0)
    peak = max(1, int(count.max()))
    tone = (count.astype(np.float64) / peak)
    image = np.empty(count.shape + (3,), np.uint8)
    image[:] = (255, 255, 255)
    shade = (40 + tone * 180).astype(np.uint8)
    present = count > 0
    image[present, 0] = shade[present]
    image[present, 1] = shade[present]
    image[present, 2] = shade[present]
    return image


def write_review(snap, out_dir):
    from PIL import Image
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    counts = summarize(snap)
    z_star = _median_index(snap.occupied, 0)
    y_star = _median_index(snap.occupied, 1)
    x_star = _median_index(snap.occupied, 2)
    y0 = max(0, y_star - 8)
    y1 = min(snap.ny, y_star + 8)
    slab = np.zeros(snap.states.shape, bool)
    slab[:, y0:y1, :] = True
    scale_large = 4
    scale_small = 2
    occupied_view = paint_occupied(snap.occupied, scale_large)
    free_full = paint_mask(snap.free, COLOR_FREE, scale_large)
    free_cut = paint_mask(snap.free & slab, COLOR_FREE, scale_large)
    unknown_full = paint_mask(snap.unknown, COLOR_UNKNOWN, scale_large)
    unknown_cut = paint_mask(snap.unknown & slab, COLOR_UNKNOWN, scale_large)
    slab_view = paint_states(snap, slab, scale_small)
    overview_occupied = paint_occupied(snap.occupied, scale_small)
    overview_free = paint_mask(snap.free, COLOR_FREE, scale_small)
    overview_unknown = paint_mask(snap.unknown, COLOR_UNKNOWN, scale_small)

    def panel(raster, title):
        image = _vstack((_caption(title, raster.image.shape[1]), _pil(raster.image)), gap=4)
        return image

    grid = _grid_line(snap)
    occupied_header = _banner([
        "Occupied voxels, colored by voxel z",
        _range_line(snap, snap.occupied, "Occupied"),
        f"Occupied columns {counts['occupied_columns']}. Top-face plot uses measured z = floor + (top index + 1) × resolution.",
        grid,
    ], occupied_view.image.shape[1] * 2 + 24, size=30)
    metric_path = out_dir / "_surface_axes.png"
    render_metric_surface(snap, metric_path)
    metric = Image.open(metric_path)
    occupied = _vstack((
        occupied_header,
        _hstack((
            panel(occupied_view, "Every occupied voxel. Vertical stacks do not hide each other."),
            _vstack((
                _caption("Measured occupied top face, orthographic axes in metres", metric.width),
                metric,
            ), gap=4),
        )),
    ))
    free = _vstack((
        _banner([
            "Free voxels",
            _range_line(snap, snap.free, "Free"),
            f"Free columns {counts['free_columns']} are not the same thing as free voxels {counts['free_voxels']}.",
            f"Right view keeps only iy {y0}–{y1 - 1}, through the median occupied voxel. Empty pixels there are not free.",
            grid,
        ], free_full.image.shape[1] * 2 + 24, size=34),
        _hstack((
            panel(free_full, "All free voxels, visible shell"),
            panel(free_cut, f"Free voxels in iy {y0}–{y1 - 1}"),
        )),
        _hstack((
            _slice_panel(snap, "xy", z_star, f"XY through median occupied voxel, iz {z_star}, z center {snap.origin[2] + (z_star + 0.5) * snap.resolution:.3f} m"),
            _slice_panel(snap, "xz", y_star, f"XZ through median occupied voxel, iy {y_star}, y center {snap.origin[1] + (y_star + 0.5) * snap.resolution:.3f} m"),
        )),
    ))
    unknown = _vstack((
        _banner([
            "Unknown voxels",
            _range_line(snap, snap.unknown, "Unknown"),
            (
                f"Unknown columns {counts['unknown_columns']}; "
                f"unknown voxels inside those columns {counts['unknown_voxels_in_unknown_columns']}; "
                f"unknown voxels inside occupied columns {counts['unknown_voxels_in_occupied_columns']} "
                f"across {counts['occupied_columns_with_unknown_voxels']} columns."
            ),
            "An occupied column is not an unknown column, even where it still contains unknown voxels.",
            grid,
        ], unknown_full.image.shape[1] * 2 + 24, size=30),
        _hstack((
            panel(unknown_full, "All unknown voxels, visible shell"),
            panel(unknown_cut, f"Unknown voxels in iy {y0}–{y1 - 1}"),
        )),
    ))
    unknown_columns = snap.column == COL_UNKNOWN
    any_unknown = snap.unknown.any(axis=0)
    mixed = (snap.column == COL_OCCUPIED) & any_unknown
    maps = _hstack((
        _frame_map(_class_map(snap), snap, "Column class. Magenta: occupied column that still has unknown voxels."),
        _frame_map(_binary_map(unknown_columns, (0, 0, 0)), snap, f"Native unknown columns only: {counts['unknown_columns']}"),
        _frame_map(_binary_map(any_unknown, (0, 0, 0)), snap, f"Columns with any unknown voxel: {int(any_unknown.sum())}"),
        _frame_map(_binary_map(mixed, (0, 0, 0)), snap, f"Unknown voxels inside occupied columns: {counts['occupied_columns_with_unknown_voxels']}"),
    ))
    inactive = _frame_map(
        _inactive_map(snap), snap,
        f"Inactive cells per column (not unknown). Total inactive voxels {counts['inactive_voxels']}. Darker means more.",
    )
    columns = _vstack((
        _banner([
            "Projected columns versus 3D unknown voxels",
            (
                f"Column partition: occupied {counts['occupied_columns']}, free {counts['free_columns']}, "
                f"unknown {counts['unknown_columns']}, inactive {counts['inactive_columns']}."
            ),
            "The second map is the native unknown-column class. The third map is every column that contains a 3D unknown voxel. The fourth map is their difference.",
            "columns.csv top_z is 0 on non-occupied columns; that sentinel is not drawn as a surface.",
            "Inactive cells sit on the high-Y wall. They are not unknown voxels.",
        ], maps.width, size=34),
        maps,
        inactive,
        _swatch_legend((
            (COLOR_OCCUPIED, "Occupied column, no unknown voxel"),
            (COLOR_MIXED, "Occupied column with unknown voxels — not an unknown column"),
            (COLOR_FREE, "Free column"),
            (COLOR_UNKNOWN, "Unknown column"),
            (COLOR_INACTIVE, "Inactive column or, on slices, inactive cell"),
        ), maps.width),
    ))
    xy = _slice_panel(snap, "xy", z_star, f"XY through median occupied iz {z_star}")
    xz = _slice_panel(snap, "xz", y_star, f"XZ through median occupied iy {y_star}")
    yz = _slice_panel(snap, "yz", x_star, f"YZ through median occupied ix {x_star}")
    overview = _vstack((
        _banner([
            "R1948 native occupancy: free, occupied, unknown",
            (
                f"Voxels occupied {counts['occupied_voxels']}, free {counts['free_voxels']}, "
                f"unknown {counts['unknown_voxels']}, inactive {counts['inactive_voxels']}."
            ),
            (
                f"Columns occupied {counts['occupied_columns']}, free {counts['free_columns']}, "
                f"unknown {counts['unknown_columns']}."
            ),
            _range_line(snap, snap.occupied, "Occupied extent"),
            _range_line(snap, snap.free, "Free extent"),
            _range_line(snap, snap.unknown, "Unknown extent"),
            (
                f"Y slab iy {y0}–{y1 - 1} "
                f"({snap.origin[1] + y0 * snap.resolution:.3f}–{snap.origin[1] + y1 * snap.resolution:.3f} m) "
                "cuts the median occupied voxel. It is a viewing window, not missing data."
            ),
            grid,
        ], max(overview_occupied.image.shape[1] * 3, maps.width), size=36),
        _hstack((
            panel(overview_occupied, "Occupied extent, color = z"),
            panel(overview_free, "Free extent"),
            panel(overview_unknown, "Unknown extent"),
        )),
        _hstack((
            panel(slab_view, f"Interior slab iy {y0}–{y1 - 1}, all states"),
            xy,
            xz,
        )),
        _hstack((
            _frame_map(_binary_map(unknown_columns, (0, 0, 0)), snap, f"2D unknown columns {counts['unknown_columns']}"),
            _frame_map(_binary_map(mixed, (0, 0, 0)), snap, f"3D unknown inside occupied columns {counts['occupied_columns_with_unknown_voxels']}"),
            yz,
        )),
        _swatch_legend((
            (COLOR_OCCUPIED, "Occupied voxel / column"),
            (COLOR_FREE, "Free voxel / column"),
            (COLOR_UNKNOWN, "Unknown voxel / unknown column"),
            (COLOR_INACTIVE, "Inactive cell (native code 3), not unknown"),
        ), 900),
    ))
    written = {}
    for name, image in (
        ("overview", overview),
        ("occupied", occupied),
        ("free", free),
        ("unknown", unknown),
        ("columns", columns),
    ):
        path = out_dir / f"{name}.png"
        size = _save(image, path)
        written[name] = {"path": str(path), "width": size[0], "height": size[1], "bytes": path.stat().st_size}
    metric_path.unlink(missing_ok=True)
    return written


def _sha256(path):
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for block in iter(lambda: handle.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def _peak_rss_kib():
    for line in Path("/proc/self/status").read_text(encoding="utf-8").splitlines():
        if line.startswith("VmHWM:"):
            return int(line.split()[1])
    return None


def _repo_root():
    for parent in Path(__file__).resolve().parents:
        if (parent / ".git").exists():
            return parent
    return Path(__file__).resolve().parents[3]


def _git_state(cwd):
    import subprocess
    try:
        revision = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=cwd, text=True).strip()
        dirty = subprocess.check_output(["git", "status", "--porcelain"], cwd=cwd, text=True)
    except Exception as exc:
        return {"revision": None, "dirty_files": None, "error": str(exc)}
    return {"revision": revision, "dirty_files": len([line for line in dirty.splitlines() if line.strip()])}


def _plain(value):
    if isinstance(value, dict):
        return {str(key): _plain(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_plain(item) for item in value]
    if isinstance(value, (np.integer,)):
        return int(value)
    if isinstance(value, (np.floating,)):
        return float(value)
    return value


def _write_result(path, status, payload):
    counts = payload.get("details", {}).get("counts", {})
    images = payload.get("images", {})
    lines = [
        "# R1948 三态占用可视化检查",
        "",
        f"- 状态: {status}",
        f"- 提交: {payload.get('git', {}).get('revision')}",
        f"- 工作树脏文件数: {payload.get('git', {}).get('dirty_files')}",
        f"- 耗时秒: {payload.get('seconds')}",
        f"- 峰值内存 KiB: {payload.get('peak_rss_kib')}",
        f"- Python: {payload.get('python')}",
        "",
        "## 计数",
        "",
        f"- 占用体素: {counts.get('occupied_voxels')}",
        f"- 自由体素: {counts.get('free_voxels')}",
        f"- 未知体素: {counts.get('unknown_voxels')}",
        f"- 非活动体素: {counts.get('inactive_voxels')}",
        f"- 占用列: {counts.get('occupied_columns')}",
        f"- 自由列: {counts.get('free_columns')}",
        f"- 未知列: {counts.get('unknown_columns')}",
        f"- 占用列中的未知体素: {counts.get('unknown_voxels_in_occupied_columns')}",
        f"- 未知列中的未知体素: {counts.get('unknown_voxels_in_unknown_columns')}",
        "",
        "## 图像",
        "",
    ]
    for name, image in images.items():
        lines.append(f"- {name}: {image.get('width')}×{image.get('height')} {image.get('bytes')} bytes {image.get('path')}")
    if payload.get("problems"):
        lines.extend(["", "## 问题", ""])
        lines.extend(f"- {item}" for item in payload["problems"])
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main(argv=None):
    parser = argparse.ArgumentParser(description="Render one native occupancy snapshot to static PNGs.")
    parser.add_argument("--case", required=True)
    parser.add_argument("--native", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--expected-occupied-columns", type=int, default=EXPECTED_COLUMNS[0])
    parser.add_argument("--expected-free-columns", type=int, default=EXPECTED_COLUMNS[1])
    parser.add_argument("--expected-unknown-columns", type=int, default=EXPECTED_COLUMNS[2])
    parser.add_argument("--expected-revision", type=int, default=EXPECTED_REVISION)
    args = parser.parse_args(argv)
    os.environ.setdefault("MPLBACKEND", "Agg")
    started = time.perf_counter()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    status = "fail"
    problems = []
    details = {}
    images = {}
    try:
        snap = load_case(args.case)
        details = cross_check(
            snap,
            args.native,
            (args.expected_occupied_columns, args.expected_free_columns, args.expected_unknown_columns),
            args.expected_revision,
        )
        images = write_review(snap, out)
        for image in images.values():
            if image["width"] < MIN_PNG[0] or image["height"] < MIN_PNG[1]:
                problems.append(f"png smaller than {MIN_PNG}: {image}")
        if problems:
            status = "fail"
        else:
            status = "pass"
    except FileNotFoundError as exc:
        status = "not_evaluated"
        problems = [str(exc)]
    except ViewCheckError as exc:
        status = "fail"
        problems = list(exc.problems)
        details = exc.details
    case = Path(args.case)
    native = Path(args.native)
    payload = {
        "status": status,
        "problems": problems,
        "details": details,
        "images": images,
        "seconds": round(time.perf_counter() - started, 3),
        "peak_rss_kib": _peak_rss_kib(),
        "python": platform.python_version(),
        "platform": platform.platform(),
        "git": _git_state(_repo_root()),
        "command": " ".join(["python3", str(Path(__file__).resolve()), *([] if argv is None else [])]),
        "argv": [] if argv is None else list(argv),
        "inputs": {
            name: _sha256(path)
            for name, path in (
                ("states.bin", case / "states.bin"),
                ("active.bin", case / "active.bin"),
                ("surface.json", case / "surface.json"),
                ("source.json", case / "source.json"),
                ("volume.json", case / "volume.json"),
                ("native.bin", native / "native.bin"),
                ("projection.npz", native / "projection.npz"),
                ("columns.csv", native / "columns.csv"),
            )
            if path.is_file()
        },
    }
    # The recorded command is the process command line when launched as a script.
    payload["command"] = " ".join(["python3", *(__import__("sys").argv)])
    (out / "check.json").write_text(json.dumps(_plain(payload), indent=2, sort_keys=True) + "\n", encoding="utf-8")
    _write_result(out / "RESULT.md", status, payload)
    print(json.dumps({"status": status, "seconds": payload["seconds"], "peak_rss_kib": payload["peak_rss_kib"], "problems": problems}, ensure_ascii=False))
    if status == "pass":
        return 0
    if status == "not_evaluated":
        return 2
    return 1
