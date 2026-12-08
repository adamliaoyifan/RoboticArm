"""Suitcase visuals for Gazebo.

Unit-AABB sources live in ``luggage_gazebo/models/suitcase_loafbrr`` and
``suitcase_vintage`` (lying Z-up, 1x1x1, centered). Pickup never spawns those
two: Fortress ogre2 caches GPU meshes by URI, so sharing one STL with SDF
``<scale>`` makes later boxes render at the first scale.

Pickup mesh assets have unique pre-scaled models for each visual and size tier.
Collision is ``meshes/suitcase_shell.stl``: the scaled visual STL after soft
straps are removed. Visual is a copy of the family DAE with the same vertex
scale, ``Z_UP``, and a diffuse texture pointing at the copied ``suitcase.png``.
Spawn references those per-model URIs at scale 1 1 1.
"""

from __future__ import division

import json
from luggage_description.gazebo_spawn_collision import BOX_FULL_MASK
import math
import os
import re
import shutil
import struct

# Gazebo model:// names (folders under luggage_gazebo/models).
VISUAL_LOAFBRR = "suitcase_loafbrr"
VISUAL_VINTAGE = "suitcase_vintage"
VISUAL_IDS = (VISUAL_LOAFBRR, VISUAL_VINTAGE)

# Catalog ``model`` (size slot) -> which mesh family to show.
# Vintage medium (standard) is YOLO-blind at the 640x360 D555 profile
# (Gate-4: conf ~0.11 < 0.20 cargo floor, DETECT_NO_CLOUD). Loafbrr is
# accepted on carryon/large at the same floor.
DEFAULT_MODEL_VISUAL = {
    "suitcase_carryon": VISUAL_LOAFBRR,
    "suitcase_standard": VISUAL_LOAFBRR,
    "suitcase_large": VISUAL_LOAFBRR,
}

# Gazebo Fortress ogre2 crashes on runtime OBJ import (GUI + camera render
# threads both CreateMesh → HardwareBuffer already locked). Collision stays
# the STL. Visual is the COLLADA mesh; the sized copy embeds the PNG so
# SDF material does not have to repaint it.
MESH_FILE = "meshes/suitcase.stl"
SHELL_MESH_FILE = "meshes/suitcase_shell.stl"
VISUAL_MESH_FILE = "meshes/suitcase.dae"
TEXTURE_ASSET_FILES = (
    "suitcase.dae",
    "suitcase.png",
    "material.mtl",
    "suitcase.obj",
)
# Legacy path for tests that still exercise write_scaled_stl.
SCALED_MESH_DIR = "/tmp/luggage_gz_scaled_meshes"

VISUAL_DIFFUSE = {
    VISUAL_LOAFBRR: ("0.12 0.12 0.15 1", "0.20 0.20 0.24 1"),
    VISUAL_VINTAGE: ("0.32 0.24 0.14 1", "0.48 0.36 0.20 1"),
}

# Discrete pickup sizes. Spawn picks one of these; it does not sample the
# continuous envelope. ``catalog_id`` matches box_catalog.yaml.example.
SIZE_TIERS = (
    ("small", (0.55, 0.40, 0.25), 8.0, "carryon"),
    ("medium", (0.70, 0.45, 0.28), 15.0, "standard"),
    ("large", (0.80, 0.50, 0.32), 23.0, "large"),
)

# Inch sizes. Standing height_cm = round(inch * 2.54) + 2, which
# reproduces the 20-26 series (53, 58, 63, 68). Width/depth continue that
# 1 cm grid: width +2/+3 cm and depth +2 cm per 2-inch step. Retail
# 28/30/32 in. cases sit in this band (SafariBags 28 in. 71x46x30 cm and
# 32 in. 81x51x36 cm; Amazon 30 in. 78x53x32 cm; Chinese 28/32 in. charts
# 47x78x28 and 53x88x30 cm). Lying spawn size is (X, Y, Z) = (width,
# standing height, depth). Masses follow the catalog affine density,
# clamped to the 2..23 kg band. inch20-26 carry the TEXTURED assets
# (suitcase.dae visual + suitcase.stl collision, the mesh-only campaign
# line; sizes/masses match those model dirs exactly); inch28-32 are
# STL-shared (write_inch_suitcase_models output).
INCH_SIZE_TIERS = (
    ("inch20", (0.35, 0.53, 0.22), 5.67, "inch20"),
    ("inch22", (0.37, 0.58, 0.24), 7.41, "inch22"),
    ("inch24", (0.40, 0.63, 0.25), 9.40, "inch24"),
    ("inch26", (0.42, 0.68, 0.27), 12.02, "inch26"),
    ("inch28", (0.45, 0.73, 0.30), 16.35, "inch28"),
    ("inch30", (0.47, 0.78, 0.32), 20.49, "inch30"),
    ("inch32", (0.50, 0.83, 0.34), 23.0, "inch32"),
)
INCH_TIER_NAMES = frozenset(item[0] for item in INCH_SIZE_TIERS)

ALL_SIZE_TIERS = SIZE_TIERS + INCH_SIZE_TIERS


def iter_size_tiers():
    """Catalog tiers, then the inch sizes."""
    return SIZE_TIERS + INCH_SIZE_TIERS

SIZED_MANIFEST_NAME = "sized_suitcases.json"


def visual_id_for_entry(entry):
    """Return a VISUAL_* id for a catalog entry dict."""
    explicit = str(entry.get("visual") or "").strip()
    if explicit in VISUAL_IDS:
        return explicit
    model = str(entry.get("model") or "suitcase_standard")
    return DEFAULT_MODEL_VISUAL.get(model, VISUAL_LOAFBRR)


def mesh_uri(visual_id):
    visual_id = visual_id if visual_id in VISUAL_IDS else VISUAL_LOAFBRR
    return "model://%s/%s" % (visual_id, MESH_FILE)


def sized_model_name(visual_id, tier):
    """Gazebo model folder for a pre-scaled visual x size-tier pair."""
    visual_id = visual_id if visual_id in VISUAL_IDS else VISUAL_LOAFBRR
    return "%s_%s" % (visual_id, str(tier).strip().lower())


def sized_mesh_uri(visual_id, tier):
    """Full sized STL. The observable-reference measurement reads this file."""
    return "model://%s/%s" % (sized_model_name(visual_id, tier), MESH_FILE)


def sized_shell_mesh_uri(visual_id, tier):
    """Collision mesh: the sized visual STL with soft straps removed."""
    return "model://%s/%s" % (sized_model_name(visual_id, tier), SHELL_MESH_FILE)


def sized_visual_mesh_uri(visual_id, tier):
    """Textured visual mesh. Unique per sized model so ogre2 does not alias it."""
    return "model://%s/%s" % (
        sized_model_name(visual_id, tier), VISUAL_MESH_FILE)


def size_tier_name(size, atol=1e-3):
    """Return the tier name if *size* matches a registered tier, else None."""
    if size is None or len(size) < 3:
        return None
    for name, spec, _mass, _catalog_id in iter_size_tiers():
        if all(abs(float(size[i]) - float(spec[i])) <= atol for i in range(3)):
            return name
    return None


def source_stl_path(visual_id, models_root):
    """Absolute path to the unit AABB STL under a Gazebo models directory."""
    visual_id = visual_id if visual_id in VISUAL_IDS else VISUAL_LOAFBRR
    return os.path.join(models_root, visual_id, MESH_FILE)


def sized_stl_path(visual_id, tier, models_root):
    return os.path.join(
        models_root, sized_model_name(visual_id, tier), MESH_FILE)


def sized_suitcases_manifest_path(models_root):
    return os.path.join(models_root, SIZED_MANIFEST_NAME)


def scaled_stl_path(model_name, dest_dir=SCALED_MESH_DIR):
    """Unique per-spawn STL path. Kept for unit tests of write_scaled_stl."""
    return os.path.join(dest_dir, "%s.stl" % model_name)


def _cross(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def iter_stl_vertices(path):
    """Yield (x, y, z) vertices from a binary STL."""
    with open(path, "rb") as handle:
        header = handle.read(80)
        if len(header) < 80:
            raise IOError("truncated STL header: %s" % path)
        n_raw = handle.read(4)
        if len(n_raw) < 4:
            raise IOError("truncated STL triangle count: %s" % path)
        count = struct.unpack("<I", n_raw)[0]
        for _ in range(count):
            rec = handle.read(50)
            if len(rec) < 50:
                raise IOError("truncated STL triangles: %s" % path)
            nums = struct.unpack("<12fH", rec)
            yield nums[3:6]
            yield nums[6:9]
            yield nums[9:12]


# A soft strap is a separate mesh component that owns one side face and is
# only a few centimetres thick. The hard shell faces are much taller.
SOFT_STRAP_MAX_TRIANGLES = 80
SOFT_STRAP_MAX_THICKNESS_M = 0.04


def _read_stl_triangles(path):
    triangles = []
    with open(path, "rb") as handle:
        header = handle.read(80)
        if len(header) < 80:
            raise IOError("truncated STL header: %s" % path)
        count_raw = handle.read(4)
        if len(count_raw) < 4:
            raise IOError("truncated STL triangle count: %s" % path)
        count = struct.unpack("<I", count_raw)[0]
        for _ in range(count):
            record = handle.read(50)
            if len(record) < 50:
                raise IOError("truncated STL triangles: %s" % path)
            nums = struct.unpack("<12fH", record)
            triangles.append((nums[3:6], nums[6:9], nums[9:12]))
    if not triangles:
        raise ValueError("empty STL: %s" % path)
    return triangles


def _vertex_key(vertex):
    return (round(vertex[0], 3), round(vertex[1], 3), round(vertex[2], 3))


def _component_touching_face(triangles, axis, sign):
    """Triangles connected to the vertices that lie on one AABB face."""
    buckets = {}
    for index, tri in enumerate(triangles):
        for vertex in tri:
            buckets.setdefault(_vertex_key(vertex), []).append(index)
    neighbors = [set() for _ in triangles]
    for indices in buckets.values():
        for index in indices:
            neighbors[index].update(indices)
    face = max(vertex[axis] for tri in triangles for vertex in tri)
    if sign < 0:
        face = min(vertex[axis] for tri in triangles for vertex in tri)
    stack = [
        index for index, tri in enumerate(triangles)
        if any(abs(vertex[axis] - face) <= 0.002 for vertex in tri)
    ]
    seen = set()
    while stack:
        index = stack.pop()
        if index in seen:
            continue
        seen.add(index)
        stack.extend(neighbors[index] - seen)
    return seen


def _is_soft_strap(triangles, indices):
    if not indices or len(indices) > SOFT_STRAP_MAX_TRIANGLES:
        return False
    heights = [vertex[2] for index in indices for vertex in triangles[index]]
    return max(heights) - min(heights) < SOFT_STRAP_MAX_THICKNESS_M


def _shell_triangles(path):
    """Visual-mesh triangles with thin side straps removed."""
    triangles = _read_stl_triangles(path)
    dropped = set()
    for axis in (0, 1):
        for sign in (1, -1):
            owned = _component_touching_face(triangles, axis, sign)
            if _is_soft_strap(triangles, owned):
                dropped.update(owned)
    kept = [triangles[index] for index in range(len(triangles)) if index not in dropped]
    if not kept:
        raise ValueError("soft-strap removal left no shell: %s" % path)
    return triangles, kept


def write_shell_collision_mesh(src_path, dest_path):
    """Write the visual mesh without soft straps. This is the collision asset."""
    _triangles, kept = _shell_triangles(src_path)
    os.makedirs(os.path.dirname(os.path.abspath(dest_path)), exist_ok=True)
    with open(dest_path, "wb") as handle:
        handle.write(b"shell collision without soft straps".ljust(80, b"\0")[:80])
        handle.write(struct.pack("<I", len(kept)))
        for tri in kept:
            (ax, ay, az), (bx, by, bz), (cx, cy, cz) = tri
            ux, uy, uz = bx - ax, by - ay, bz - az
            vx, vy, vz = cx - ax, cy - ay, cz - az
            nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
            norm = (nx * nx + ny * ny + nz * nz) ** 0.5 or 1.0
            handle.write(struct.pack(
                "<12fH", nx / norm, ny / norm, nz / norm,
                ax, ay, az, bx, by, bz, cx, cy, cz, 0))
    return dest_path


def collision_bounds_without_soft_straps(path):
    """Shell box after dropping thin side straps, plus its center shift.

    The link origin stays the full-mesh AABB center, so the returned offset
    is where the smaller collision box sits in that frame. Size is the
    remaining shell. A mesh with no thin face-owning component returns the
    full AABB and a zero offset.
    """
    triangles, kept = _shell_triangles(path)

    def bounds(selection):
        points = [vertex for tri in selection for vertex in tri]
        mins = [min(point[axis] for point in points) for axis in range(3)]
        maxs = [max(point[axis] for point in points) for axis in range(3)]
        return mins, maxs

    shell_min, shell_max = bounds(kept)
    full_min, full_max = bounds(triangles)
    size = tuple(shell_max[axis] - shell_min[axis] for axis in range(3))
    offset = tuple(
        (shell_min[axis] + shell_max[axis]) / 2.0
        - (full_min[axis] + full_max[axis]) / 2.0
        for axis in range(3))
    return size, offset


def mesh_top_footprint(path, z_band_frac=0.01, z_band_min=0.005):
    """Axis-aligned box of the top-face vertices plus full mesh height.

    Width/depth are the XY span of vertices within ``max(frac*h, min)`` of
    zmax (the lid / top face a top-down camera sits on). Height is the
    full vertex AABB Z. A full-mesh XY AABB overestimates the body on
    tapered meshes (vintage handles / sloped sides).
    """
    xs, ys, zs = [], [], []
    for x, y, z in iter_stl_vertices(path):
        xs.append(x)
        ys.append(y)
        zs.append(z)
    if not zs:
        raise ValueError("empty STL: %s" % path)
    zmax, zmin = max(zs), min(zs)
    height = zmax - zmin
    band = max(float(z_band_frac) * height, float(z_band_min))
    top_x = [x for x, z in zip(xs, zs) if z >= zmax - band]
    top_y = [y for y, z in zip(ys, zs) if z >= zmax - band]
    if not top_x:
        return [max(xs) - min(xs), max(ys) - min(ys), height]
    return [
        max(top_x) - min(top_x),
        max(top_y) - min(top_y),
        height,
    ]


def mesh_observable_reference(path, top_band_frac=0.25, z_bin=0.001):
    """Deterministic observable geometry of a sized suitcase STL.

    The mesh AABB equals the catalog size exactly, but a top-down camera
    observes the *surface*: a rounded lid and tapered sides. This returns
    the estimator-independent observable reference a top-view RGB-D chain
    can actually measure, derived purely from the STL vertices:

    - ``lid_z_offset``: how far the lid's modal top plane sits below the
      AABB top. The lid plateau is found by histogramming vertices in the
      top band (densest 1 mm z-bin, median of its vertices).
    - ``observable_width/depth``: XY span of the vertices at the lid
      plateau (within one bin of the modal z) — the footprint a
      horizontal-plane fit latches onto.

    Returns ``(observable_w, observable_d, lid_z_offset, full_height)``.
    """
    xs, ys, zs = [], [], []
    for x, y, z in iter_stl_vertices(path):
        xs.append(x)
        ys.append(y)
        zs.append(z)
    if not zs:
        raise ValueError("empty STL: %s" % path)
    zmax, zmin = max(zs), min(zs)
    height = zmax - zmin
    band = max(float(top_band_frac) * height, float(z_bin) * 2.0)
    top = [(x, y, z) for x, y, z in zip(xs, ys, zs) if z >= zmax - band]
    if not top:
        return max(xs) - min(xs), max(ys) - min(ys), 0.0, height
    # Densest 1 mm z-bin within the top band = the lid plateau.
    bins = {}
    for _x, _y, z in top:
        key = int(z / z_bin)
        bins.setdefault(key, []).append(z)
    modal_key = max(bins, key=lambda k: len(bins[k]))
    modal_z = sorted(bins[modal_key])[len(bins[modal_key]) // 2]
    plateau = [(x, y) for x, y, z in zip(xs, ys, zs)
               if abs(z - modal_z) <= z_bin]
    if not plateau:
        plateau = [(x, y) for x, y, _z in top]
    return (
        max(p[0] for p in plateau) - min(p[0] for p in plateau),
        max(p[1] for p in plateau) - min(p[1] for p in plateau),
        float(zmax - modal_z),
        float(height),
    )


#: Identity of the observable-reference computation. Any change to
#: ``mesh_observable_reference`` semantics (band, bin size, plateau rule)
#: MUST bump this string so evidence and GT records show the change
#: instead of silently producing different truth (PF-R5A).
OBSERVABLE_REFERENCE_VERSION = (
    "mesh_observable_reference/v1(top_band_frac=0.25,z_bin=0.001,"
    "lid=densest-bin-median,extent=plateau_band)")


class MeshReferenceError(ValueError):
    """Stable explicit failure when a mesh-observable GT reference cannot
    be resolved (PF-R5A). Callers must fail closed: never substitute
    catalog dimensions."""


def stl_sha256(path):
    """SHA-256 of an STL asset (deterministic asset identity)."""
    import hashlib

    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 16), b""):
            digest.update(chunk)
    return digest.hexdigest()


def resolve_observable_reference(models_root, size, visual_id):
    """Resolve the mesh-observable GT reference or raise (fail-closed).

    Returns a dict with width/depth/height (lid-plane observables),
    lid_offset, the reference ``version`` string, the STL ``path`` and
    its ``stl_sha256``. Raises :class:`MeshReferenceError` for an
    unknown size tier, a missing asset, an unreadable/truncated file,
    malformed/non-finite geometry, or a non-positive result. Catalog
    dimensions are never substituted.
    """
    if str(visual_id) not in VISUAL_IDS:
        # Reject BEFORE any path normalization: sized_model_name would
        # silently resolve an unknown visual id to the loafbrr asset and
        # record the requested id against the wrong STL.
        raise MeshReferenceError(
            "unknown visual id %r (known: %s)"
            % (visual_id, ", ".join(VISUAL_IDS)))
    tier = size_tier_name(size)
    if tier is None:
        raise MeshReferenceError(
            "unknown size tier: no sized model for size %r (visual %r)"
            % (list(size), visual_id))
    stl = sized_stl_path(visual_id, tier, models_root)
    if not os.path.isfile(stl):
        raise MeshReferenceError("missing STL asset: %s" % stl)
    try:
        w, d, lid_off, full_h = mesh_observable_reference(stl)
    except (IOError, OSError, ValueError, struct.error) as exc:
        raise MeshReferenceError(
            "unusable STL %s: %s: %s"
            % (stl, type(exc).__name__, exc))
    values = (w, d, lid_off, full_h)
    if not all(math.isfinite(float(v)) for v in values):
        raise MeshReferenceError(
            "malformed STL %s: non-finite observable values %r"
            % (stl, values))
    if w <= 0.0 or d <= 0.0 or full_h - lid_off <= 0.0:
        raise MeshReferenceError(
            "degenerate STL %s: observable values %r" % (stl, values))
    return {
        "width": float(w),
        "depth": float(d),
        # observable height: lid plane down to the AABB bottom
        "height": float(full_h - lid_off),
        "lid_offset": float(lid_off),
        "version": OBSERVABLE_REFERENCE_VERSION,
        "stl_path": stl,
        "stl_sha256": stl_sha256(stl),
        "visual_id": str(visual_id),
        "tier": str(tier),
    }


def write_scaled_stl(src_path, dest_path, scale):
    """Copy a binary STL with vertices multiplied by ``scale`` (W, D, H).

    Used once when generating the six pickup models. Spawn does not call this.
    """
    sx, sy, sz = (float(scale[0]), float(scale[1]), float(scale[2]))
    with open(src_path, "rb") as handle:
        header = handle.read(80)
        if len(header) < 80:
            raise IOError("truncated STL header: %s" % src_path)
        n_raw = handle.read(4)
        if len(n_raw) < 4:
            raise IOError("truncated STL triangle count: %s" % src_path)
        count = struct.unpack("<I", n_raw)[0]
        payload = handle.read(50 * count)
    if len(payload) < 50 * count:
        raise IOError("truncated STL triangles: %s" % src_path)
    chunks = [os.path.basename(dest_path).encode("ascii", "replace")[:80].ljust(80, b" "),
              struct.pack("<I", count)]
    for i in range(count):
        rec = payload[i * 50:(i + 1) * 50]
        nums = struct.unpack("<12f", rec[:48])
        v1 = (nums[3] * sx, nums[4] * sy, nums[5] * sz)
        v2 = (nums[6] * sx, nums[7] * sy, nums[8] * sz)
        v3 = (nums[9] * sx, nums[10] * sy, nums[11] * sz)
        e1 = (v2[0] - v1[0], v2[1] - v1[1], v2[2] - v1[2])
        e2 = (v3[0] - v1[0], v3[1] - v1[1], v3[2] - v1[2])
        nx, ny, nz = _cross(e1, e2)
        length = (nx * nx + ny * ny + nz * nz) ** 0.5
        if length > 1e-12:
            nx, ny, nz = nx / length, ny / length, nz / length
        else:
            nx, ny, nz = 0.0, 0.0, 1.0
        chunks.append(struct.pack(
            "<12f", nx, ny, nz, v1[0], v1[1], v1[2],
            v2[0], v2[1], v2[2], v3[0], v3[1], v3[2]))
        chunks.append(rec[48:50])
    dest_dir = os.path.dirname(dest_path)
    if dest_dir:
        os.makedirs(dest_dir, exist_ok=True)
    with open(dest_path, "wb") as handle:
        handle.write(b"".join(chunks))
    return dest_path


def file_uri(path):
    """Absolute path -> file:// URI for gz mesh loading."""
    return "file://%s" % os.path.abspath(path)


def cuboid_inertia(size, mass_kg):
    """Solid-cuboid inertia about the AABB center (ixx, iyy, izz)."""
    length, width, height = [float(v) for v in size]
    mass = float(mass_kg)
    return (
        mass * (width * width + height * height) / 12.0,
        mass * (length * length + height * height) / 12.0,
        mass * (length * length + width * width) / 12.0,
    )


def pickup_box_pose(source_xyz, source_rpy, size, yaw_offset=0.0, xy_jitter=(0.0, 0.0)):
    """World pose of a lying box whose AABB is centered on the link.

    ``source_xyz`` is the platform-top pickup point (box bottom). Link origin
    is the geometric center, so ``z = source_z + height/2``. Roll/pitch come
    from the source; yaw is source yaw plus ``yaw_offset``.
    """
    height = float(size[2])
    xyz = (
        float(source_xyz[0]) + float(xy_jitter[0]),
        float(source_xyz[1]) + float(xy_jitter[1]),
        float(source_xyz[2]) + height * 0.5,
    )
    rpy = (
        float(source_rpy[0]),
        float(source_rpy[1]),
        float(source_rpy[2]) + float(yaw_offset),
    )
    return xyz, rpy


def _mesh_geometry_xml(uri, scale):
    return (
        "          <mesh>\n"
        "            <uri>%s</uri>\n"
        "            <scale>%.6f %.6f %.6f</scale>\n"
        "          </mesh>"
        % (uri, float(scale[0]), float(scale[1]), float(scale[2]))
    )


def _box_geometry_xml(size):
    return (
        "          <box>\n"
        "            <size>%.6f %.6f %.6f</size>\n"
        "          </box>"
        % (float(size[0]), float(size[1]), float(size[2]))
    )


def pickup_visual_sdf(model_name, size, mass_kg, visual_id, visual_kind="mesh",
                      models_root=None, scaled_dir=SCALED_MESH_DIR,
                      static=True, contact_topic=None,
                      collide_bitmask=None, collision_kind="mesh",
                      lid_offset=None, collision_mesh_uri=None):
    """SDF for a pickup spawn: thirdparty suitcase mesh only.

    References a pre-scaled ``model://`` URI; it does not write a new STL.
    *models_root* and *scaled_dir* are unused (kept so callers do not
    break). The untextured primitive-box visual was removed: YOLO-World
    cannot reliably detect a textureless box, and the semantic chain is
    the accepted perception path.

    Pickup carry stays ``static=True`` so kinematic ``set_pose`` follow
    does not fight the solver. Place detach respawns the same mesh with
    ``static=False`` so the body can fall onto the container support.

    ``collision_kind="box"`` (placed bodies only, authorized 2026-10-15)
    keeps the textured mesh VISUAL for perception/depth but replaces the
    collision STL with a size-matched box primitive: a resting suitcase
    mesh on the container trimesh drives ODE trimesh-trimesh contact
    pathological (RTF ~0.03); a primitive collision carries the same
    outer extents and physical truth at a fraction of the cost.

    Spawned carry and release use ``collision_kind="mesh"`` with
    *collision_mesh_uri* pointing at the visual STL after soft straps are
    removed, so the physics surface is that hard shell. ``box_recess``
    remains available for the older catalog-AABB approximation.
    """
    del scaled_dir
    kind = str(visual_kind or "mesh").strip().lower()
    if kind != "mesh":
        raise ValueError(
            "visual_kind must be 'mesh' (textureless primitive boxes were "
            "removed: YOLO-World cannot detect them reliably), got %r"
            % (visual_kind,))
    collision = str(collision_kind or "mesh").strip().lower()
    if collision not in ("mesh", "box", "box_recess"):
        raise ValueError(
            "collision_kind must be 'mesh', 'box' or 'box_recess', got %r"
            % (collision_kind,))
    if collision == "box_recess" and lid_offset is None:
        raise ValueError(
            "collision_kind='box_recess' requires the tier lid_offset")
    tier = size_tier_name(size)
    if tier is None:
        raise ValueError(
            "mesh pickup visual requires a catalog size "
            "(small/medium/large or inch20..inch32), got %s" % (list(size),))
    # Inch campaign models share the pre-scaled STL for visual and
    # collision (no per-tier DAE). small/medium/large keep the textured DAE.
    collision_size = None
    collision_offset = (0.0, 0.0, 0.0)
    if collision == "box_recess" and models_root and tier not in INCH_TIER_NAMES:
        collision_size, collision_offset = collision_bounds_without_soft_straps(
            sized_stl_path(visual_id, tier, models_root))
    if tier in INCH_TIER_NAMES:
        stl_uri = sized_mesh_uri(visual_id, tier)
        return suitcase_sdf(
            model_name, size, mass_kg, visual_id,
            mesh_uri_override=stl_uri,
            collision_uri_override=collision_mesh_uri or stl_uri,
            mesh_already_scaled=True,
            visual_kind="mesh",
            static=bool(static),
            use_mesh_material=False,
            contact_topic=contact_topic,
            collide_bitmask=collide_bitmask,
        )
    return suitcase_sdf(
        model_name, size, mass_kg, visual_id,
        mesh_uri_override=sized_visual_mesh_uri(visual_id, tier),
        collision_uri_override=collision_mesh_uri or sized_mesh_uri(visual_id, tier),
        mesh_already_scaled=True,
        visual_kind="mesh",
        static=bool(static),
        use_mesh_material=True,
        contact_topic=contact_topic,
        collide_bitmask=collide_bitmask,
        collision_kind=collision,
        lid_offset=lid_offset,
        collision_size=collision_size,
        collision_offset=collision_offset,
    )


#: [contact-recess approximation 2026-10-19, user-frozen scope] The
#: collision box of a placed/carry box keeps the shell bottom and the
#: faces the shell actually reaches. Thin side straps are outside that
#: box, so its center shifts off the full-mesh origin. Mass and inertia
#: stay on the catalog cuboid. The crown above the lid plateau is kept
#: ONLY outside the cup's actual contact footprint: the p04 suction
#: plate measures 0.180 x 0.180 (panel-local x/z +-0.090, from the
#: panel collision STLs), so the recess footprint adds 15 mm/side for
#: grasp-alignment wander (measured contact offsets +-0.075 in r5/r6).
#: Depth per tier = lid_offset (observable reference, bottom-shared).
#: Simulation approximation for the current flat-top grasp flow only;
#: stacking support geometry is NOT validated by this shape.
CONTACT_RECESS_FOOTPRINT_M = 0.210
CONTACT_RECESS_SIDE_MARGIN_M = 0.015


def contact_recess_boxes(size, lid_offset,
                         footprint=CONTACT_RECESS_FOOTPRINT_M,
                         center_offset=(0.0, 0.0, 0.0)):
    """Box list [(name, size_xyz, pose_xyz)] for the recess composition.

    body_collision keeps the sensor-bearing name and the FULL bottom
    and side extents up to the lid plateau; four rim strips keep the
    crown band outside the cup footprint. The union equals the AABB
    minus the recess column (plateau->crown inside the footprint).
    """
    length, width, height = [float(v) for v in size]
    off = float(lid_offset)
    if not 0.0 < off < height / 2.0:
        raise ValueError(
            "lid_offset must be in (0, height/2), got %r" % (lid_offset,))
    fp = float(footprint)
    if fp >= min(length, width):
        raise ValueError(
            "recess footprint %r must stay inside the box extents %s"
            % (footprint, list(size)))
    slab_h = height - off
    band_h = off
    z_slab = -off / 2.0
    z_band = height / 2.0 - band_h / 2.0
    rim_x = (length - fp) / 2.0
    rim_y = (width - fp) / 2.0
    ox, oy, oz = (float(v) for v in center_offset)
    return [
        ("body_collision", (length, width, slab_h), (ox, oy, z_slab + oz)),
        ("rim_collision_px", (rim_x, width, band_h),
         (ox + (length - rim_x) / 2.0, oy, z_band + oz)),
        ("rim_collision_nx", (rim_x, width, band_h),
         (ox - (length - rim_x) / 2.0, oy, z_band + oz)),
        ("rim_collision_py", (fp, rim_y, band_h),
         (ox, oy + (width - rim_y) / 2.0, z_band + oz)),
        ("rim_collision_ny", (fp, rim_y, band_h),
         (ox, oy - (width - rim_y) / 2.0, z_band + oz)),
    ]


def suitcase_sdf(model_name, size, mass_kg, visual_id, mesh_uri_override=None,
                 mesh_already_scaled=False, visual_kind="mesh",
                 static=False, collision_uri_override=None,
                 use_mesh_material=False, contact_topic=None,
                 collide_bitmask=None, collision_kind="mesh",
                 lid_offset=None, collision_size=None,
                 collision_offset=(0.0, 0.0, 0.0)):
    """SDF at the link origin.

    Default mesh mode shares one STL URI for visual and collision.
    A sized pickup passes the textured DAE as *mesh_uri_override* and the
    STL as *collision_uri_override*. *use_mesh_material* omits the SDF
    ``<material>`` block so Gazebo keeps the COLLADA texture. An SDF
    diffuse color replaces that texture.

    ``collision_kind="box"`` replaces the collision STL with a box
    primitive of the same outer extents (visual mesh unchanged); the
    inertia model is the cuboid either way.

    ``collision_kind="box_recess"`` (2026-10-19) replaces it with the
    contact-recess composition: full AABB minus the crown band above
    the lid plateau inside the cup footprint (see
    CONTACT_RECESS_FOOTPRINT_M). *lid_offset* is REQUIRED for this
    kind (tier constant; no online measurement). Bottom, sides, model
    origin, mass and inertia are unchanged; every collision carries
    the same collide_bitmask; the contact sensor stays on
    body_collision.
    """
    length, width, height = [float(v) for v in size]
    mass = float(mass_kg)
    ixx, iyy, izz = cuboid_inertia(size, mass)
    ambient, diffuse = VISUAL_DIFFUSE.get(
        visual_id, VISUAL_DIFFUSE[VISUAL_LOAFBRR])
    kind = str(visual_kind or "mesh").strip().lower()
    if kind != "mesh":
        raise ValueError(
            "visual_kind must be 'mesh' (primitive-box visuals were "
            "removed), got %r" % (visual_kind,))
    collision = str(collision_kind or "mesh").strip().lower()
    if collision not in ("mesh", "box", "box_recess"):
        raise ValueError(
            "collision_kind must be 'mesh', 'box' or 'box_recess', got %r"
            % (collision_kind,))
    if collision == "box_recess" and lid_offset is None:
        raise ValueError(
            "collision_kind='box_recess' requires the tier lid_offset "
            "(bottom-shared observable constant; no online measurement)")
    uri = mesh_uri_override if mesh_uri_override else mesh_uri(visual_id)
    collision_uri = collision_uri_override if collision_uri_override else uri
    mesh_scale = (1.0, 1.0, 1.0) if mesh_already_scaled else (
        length, width, height)
    geometry = _mesh_geometry_xml(uri, mesh_scale)

    def _collision_xml(name, box_size, pose):
        return (
            "      <collision name=\"%s\">\n"
            "        <pose>%.6f %.6f %.6f 0 0 0</pose>\n"
            "        <geometry>\n"
            "          <box>\n"
            "            <size>%.6f %.6f %.6f</size>\n"
            "          </box>\n"
            "        </geometry>\n"
            "        <surface>\n"
            "          <contact><collide_bitmask>%d</collide_bitmask>"
            "</contact>\n"
            "          <friction><ode><mu>0.6</mu><mu2>0.6</mu2></ode>"
            "</friction>\n"
            "        </surface>\n"
            "      </collision>\n" % (
                name, pose[0], pose[1], pose[2],
                box_size[0], box_size[1], box_size[2],
                BOX_FULL_MASK if collide_bitmask is None
                else int(collide_bitmask)))

    if collision == "box":
        collision_geom = _box_geometry_xml((length, width, height))
        collision_blocks = (
            "      <collision name=\"body_collision\">\n"
            "        <geometry>\n"
            "%s\n"
            "        </geometry>\n"
            "        <surface>\n"
            "          <contact><collide_bitmask>%d</collide_bitmask>"
            "</contact>\n"
            "          <friction><ode><mu>0.6</mu><mu2>0.6</mu2></ode>"
            "</friction>\n"
            "        </surface>\n"
            "      </collision>\n" % (
                collision_geom,
                BOX_FULL_MASK if collide_bitmask is None
                else int(collide_bitmask)))
    elif collision == "box_recess":
        coll_size = (length, width, height) if collision_size is None else tuple(
            float(v) for v in collision_size)
        collision_blocks = "".join(
            _collision_xml(name, box_size, pose)
            for name, box_size, pose in contact_recess_boxes(
                coll_size, lid_offset, center_offset=collision_offset))
    else:
        collision_geom = _mesh_geometry_xml(collision_uri, mesh_scale)
        collision_blocks = (
            "      <collision name=\"body_collision\">\n"
            "        <geometry>\n"
            "%s\n"
            "        </geometry>\n"
            "        <surface>\n"
            "          <contact><collide_bitmask>%d</collide_bitmask>"
            "</contact>\n"
            "          <friction><ode><mu>0.6</mu><mu2>0.6</mu2></ode>"
            "</friction>\n"
            "        </surface>\n"
            "      </collision>\n" % (
                collision_geom,
                BOX_FULL_MASK if collide_bitmask is None
                else int(collide_bitmask)))
    comment_kind = visual_id
    static_xml = "    <static>true</static>\n" if static else ""
    if use_mesh_material:
        material_xml = ""
    else:
        material_xml = (
            "        <material>\n"
            "          <ambient>%s</ambient>\n"
            "          <diffuse>%s</diffuse>\n"
            "        </material>\n" % (ambient, diffuse)
        )
    xml = """<?xml version="1.0"?>
<sdf version="1.6">
  <!-- Suitcase %s visual+collision %.3f x %.3f x %.3f m, %.2f kg -->
  <model name="%s">
%s    <link name="suitcase_link">
      <inertial>
        <mass>%.4f</mass>
        <inertia>
          <ixx>%.6f</ixx><ixy>0</ixy><ixz>0</ixz>
          <iyy>%.6f</iyy><iyz>0</iyz>
          <izz>%.6f</izz>
        </inertia>
      </inertial>
      <visual name="%s_visual">
        <geometry>
%s
        </geometry>
%s      </visual>
%s    </link>
  </model>
</sdf>
""" % (
        comment_kind, length, width, height, mass, model_name, static_xml,
        mass, ixx, iyy, izz,
        model_name,
        geometry,
        material_xml,
        collision_blocks,
    )
    topic = str(contact_topic or "").strip()
    if topic:
        # Observation sensor on the existing collisions. It does not add
        # collisions and does not change friction. The contact-recess
        # composition lists ALL five bodies (r7 evidence: every collision
        # must be attributable); the single-collision kinds keep one
        # entry. gz Contact publishes only when a listed collision has
        # contacts, so an empty log is not itself proof that nothing
        # touched.
        sensor_names = (
            ["body_collision", "rim_collision_px", "rim_collision_nx",
             "rim_collision_py", "rim_collision_ny"]
            if collision == "box_recess" else ["body_collision"])
        sensor = (
            "      <sensor name=\"box_contact\" type=\"contact\">\n"
            "        <always_on>1</always_on>\n"
            "        <update_rate>50</update_rate>\n"
            "        <contact>\n"
            + "".join("          <collision>%s</collision>\n" % n
                      for n in sensor_names)
            + "          <topic>%s</topic>\n"
              "        </contact>\n"
              "      </sensor>\n" % topic)
        xml = xml.replace(
            "    </link>\n  </model>", sensor + "    </link>\n  </model>", 1)
    return xml


def _model_config_xml(name, description):
    return """<?xml version="1.0"?>
<model>
  <name>%s</name>
  <version>1.0</version>
  <sdf version="1.6">model.sdf</sdf>
  <author><name>RobotArm</name></author>
  <description>
    %s
  </description>
</model>
""" % (name, description)


def _source_mesh_dir(visual_id, models_root):
    visual_id = visual_id if visual_id in VISUAL_IDS else VISUAL_LOAFBRR
    return os.path.join(models_root, visual_id, "meshes")


def _scale_dae_vertices(text, scale):
    """Multiply the unit-cube vertex array by the catalog size.

    The family DAE is the same centered 1x1x1 frame as the STL. Scaling
    the copy keeps visual scale 1 1 1, matching the pre-scaled collision
    STL, so two sizes never share one GPU mesh URI.
    """
    match = re.search(
        r'(<float_array\b[^>]*\bid="verts-array-array"[^>]*>)([^<]*)(</float_array>)',
        text)
    if match is None:
        raise ValueError("DAE has no verts-array-array")
    sx, sy, sz = (float(scale[0]), float(scale[1]), float(scale[2]))
    nums = match.group(2).split()
    if len(nums) % 3 != 0:
        raise ValueError("DAE vertex array length is not a multiple of 3")
    scaled = []
    for index in range(0, len(nums), 3):
        scaled.append("%.7g" % (float(nums[index]) * sx))
        scaled.append("%.7g" % (float(nums[index + 1]) * sy))
        scaled.append("%.7g" % (float(nums[index + 2]) * sz))
    return text[:match.start(2)] + " ".join(scaled) + text[match.end(2):]


def _patch_textured_dae(text, scale):
    """Bind suitcase.png and mark the already Z-up vertices as Z_UP.

    The exported DAE carries UVs but a black diffuse color and a Y_UP
    tag. Gazebo would rotate that tag and paint over the texture if an
    SDF material were also set. This patch is applied only to the sized
    copy.
    """
    if "<up_axis>Y_UP</up_axis>" not in text and "<up_axis>Z_UP</up_axis>" not in text:
        raise ValueError("DAE has no up_axis")
    text = text.replace("<up_axis>Y_UP</up_axis>", "<up_axis>Z_UP</up_axis>", 1)
    text = _scale_dae_vertices(text, scale)
    if 'semantic="TEXCOORD"' not in text:
        raise ValueError("DAE has no TEXCOORD input")
    text = text.replace(
        'semantic="TEXCOORD" source="#texcoords-array"',
        'semantic="TEXCOORD" source="#texcoords-array" set="0"',
        1)
    diffuse = re.search(
        r"<diffuse>\s*<color>[^<]*</color>\s*</diffuse>", text)
    if diffuse is None:
        raise ValueError("DAE has no diffuse color to replace")
    text = (
        text[:diffuse.start()]
        + '<diffuse><texture texture="suitcase_png-sampler" texcoord="0"/></diffuse>'
        + text[diffuse.end():]
    )
    ambient = re.search(r"<ambient>\s*<color>[^<]*</color>\s*</ambient>", text)
    if ambient is None:
        raise ValueError("DAE has no ambient color")
    text = (
        text[:ambient.start()]
        + "<ambient><color>1.0 1.0 1.0 1.0</color></ambient>"
        + text[ambient.end():]
    )
    transparency = re.search(
        r"<transparency>\s*<float>[^<]*</float>\s*</transparency>", text)
    if transparency is None:
        raise ValueError("DAE has no transparency")
    text = (
        text[:transparency.start()]
        + "<transparency><float>0.0</float></transparency>"
        + text[transparency.end():]
    )
    sampler = (
        "<newparam sid=\"suitcase_png-surface\">"
        "<surface type=\"2D\"><init_from>suitcase_png</init_from></surface>"
        "</newparam>"
        "<newparam sid=\"suitcase_png-sampler\">"
        "<sampler2D><source>suitcase_png-surface</source></sampler2D>"
        "</newparam>"
    )
    if "<profile_COMMON>" not in text:
        raise ValueError("DAE has no profile_COMMON")
    text = text.replace("<profile_COMMON>", "<profile_COMMON>" + sampler, 1)
    images = (
        "<library_images><image id=\"suitcase_png\" name=\"suitcase_png\">"
        "<init_from>suitcase.png</init_from></image></library_images>"
    )
    if "<library_effects>" not in text:
        raise ValueError("DAE has no library_effects")
    text = text.replace("<library_effects>", images + "<library_effects>", 1)
    if "suitcase.png" not in text:
        raise ValueError("textured DAE did not reference suitcase.png")
    return text


def _copy_texture_assets(visual_id, model_dir, models_root, scale):
    """Copy dae/png/mtl/obj and write the scaled textured DAE."""
    source_dir = _source_mesh_dir(visual_id, models_root)
    dest_dir = os.path.join(model_dir, "meshes")
    os.makedirs(dest_dir, exist_ok=True)
    for name in TEXTURE_ASSET_FILES:
        src = os.path.join(source_dir, name)
        if not os.path.isfile(src):
            raise IOError("missing texture asset: %s" % src)
        if name == "suitcase.dae":
            continue
        shutil.copyfile(src, os.path.join(dest_dir, name))
    dae_src = os.path.join(source_dir, "suitcase.dae")
    with open(dae_src, "r", encoding="utf-8") as handle:
        patched = _patch_textured_dae(handle.read(), scale)
    dest_dae = os.path.join(dest_dir, "suitcase.dae")
    with open(dest_dae, "w", encoding="utf-8") as handle:
        handle.write(patched)
    return dest_dae


def write_inch_suitcase_models(models_root, tiers=None):
    """Write loafbrr inch-tier models (STL visual+collision, scale 1 1 1).

    Matches ``suitcase_loafbrr_inch20`` packaging. Does not rewrite the
    six small/medium/large ``sized_suitcases.json`` manifest. Spawn must
    not call this.
    """
    visual_id = VISUAL_LOAFBRR
    src = source_stl_path(visual_id, models_root)
    if not os.path.isfile(src):
        raise IOError("missing unit STL: %s" % src)
    wanted = None if tiers is None else set(str(name) for name in tiers)
    records = {}
    for tier, size, mass_kg, catalog_id in INCH_SIZE_TIERS:
        if wanted is not None and tier not in wanted:
            continue
        name = sized_model_name(visual_id, tier)
        dest_stl = sized_stl_path(visual_id, tier, models_root)
        write_scaled_stl(src, dest_stl, size)
        model_dir = os.path.join(models_root, name)
        os.makedirs(os.path.join(model_dir, "meshes"), exist_ok=True)
        measure = mesh_top_footprint(dest_stl)
        write_shell_collision_mesh(dest_stl, os.path.join(
            model_dir, SHELL_MESH_FILE))
        sdf = suitcase_sdf(
            name, size, mass_kg, visual_id,
            mesh_uri_override=sized_mesh_uri(visual_id, tier),
            collision_uri_override=sized_shell_mesh_uri(visual_id, tier),
            mesh_already_scaled=True,
            visual_kind="mesh",
            use_mesh_material=False,
        )
        with open(os.path.join(model_dir, "model.sdf"), "w") as handle:
            handle.write(sdf)
        with open(os.path.join(model_dir, "model.config"), "w") as handle:
            handle.write(_model_config_xml(
                name,
                "Pre-scaled %s %s suitcase. Visual is the full STL. "
                "Collision is suitcase_shell.stl, the same mesh without "
                "soft straps." % (visual_id, tier),
            ))
        records[name] = {
            "visual_id": visual_id,
            "tier": tier,
            "catalog_id": catalog_id,
            "size": [float(v) for v in size],
            "measure_size": [float(v) for v in measure],
            "mass_kg": float(mass_kg),
            "uri": sized_mesh_uri(visual_id, tier),
            "visual_uri": sized_mesh_uri(visual_id, tier),
            "collision_uri": sized_shell_mesh_uri(visual_id, tier),
        }
    return records




def _dae_vertex_extents(path):
    """Vertex-array extents of a COLLADA visual, in its own units."""
    import xml.etree.ElementTree as ET

    root = ET.parse(path).getroot()
    vals = []
    for fa in root.iter():
        if not fa.tag.endswith("float_array"):
            continue
        if not str(fa.get("id") or "").lower().startswith("verts"):
            continue
        vals.extend(float(v) for v in fa.text.split())
    if not vals:
        return None
    points = [vals[i:i + 3] for i in range(0, len(vals) - 2, 3)]
    return [max(p[k] for p in points) - min(p[k] for p in points)
            for k in range(3)]


def _stl_vertex_extents(path):
    """Vertex extents of a binary STL (normals skipped)."""
    xs, ys, zs = [], [], []
    for x, y, z in iter_stl_vertices(path):
        xs.append(x)
        ys.append(y)
        zs.append(z)
    return [max(xs) - min(xs), max(ys) - min(ys), max(zs) - min(zs)]


def sized_asset_records(models_root):
    """One machine-readable truth record per REGISTERED tier, from disk.

    The single source for spawn/GT references, the placed-body primitive
    collision size and asset hashes (G3 wave 3: one pipeline, every
    asset; register a tier, run sync, check passes). Deterministic:
    sorted keys, no timestamps, values from the on-disk meshes.
    """
    import hashlib

    records = {}
    for tier, size, mass_kg, catalog_id in iter_size_tiers():
        for visual_id in VISUAL_IDS:
            name = sized_model_name(visual_id, tier)
            stl = sized_stl_path(visual_id, tier, models_root)
            dae = os.path.join(os.path.dirname(stl), VISUAL_MESH_FILE)
            if not os.path.isfile(stl):
                continue
            # measure_size keeps the historical mesh_top_footprint
            # schema (top-band W/D + full height); the GT observable
            # reference's lid_offset IS stored (2026-10-19): the
            # contact-recess collision consumes it as a tier constant
            # so no runtime path re-measures geometry.
            w, d, h = mesh_top_footprint(stl)
            _ow, _od, lid_off, _fh = mesh_observable_reference(stl)
            records[name] = {
                "catalog_id": catalog_id,
                "collision_uri": "model://%s/%s" % (name, SHELL_MESH_FILE),
                "contact_recess_footprint": CONTACT_RECESS_FOOTPRINT_M,
                "lid_offset": round(float(lid_off), 6),
                "mass_kg": mass_kg,
                "measure_size": [w, d, h],
                "primitive_collision_size": [float(v) for v in size],
                "size": [float(v) for v in size],
                "tier": tier,
                "uri": "model://%s/%s" % (name, MESH_FILE),
                "visual_id": visual_id,
                "visual_uri": "model://%s/%s" % (name, VISUAL_MESH_FILE),
                "stl_sha256": hashlib.sha256(
                    open(stl, "rb").read()).hexdigest(),
                "dae_sha256": (
                    hashlib.sha256(open(dae, "rb").read()).hexdigest()
                    if os.path.isfile(dae) else None),
            }
    return records


def _retarget_collision_uri(sdf_path, uri, scale=None):
    """Point one model's collision geometry at the shell mesh."""
    with open(sdf_path, encoding="utf-8") as handle:
        text = handle.read()

    def replace(match):
        block = match.group(0)
        if "<box>" in block:
            scale_text = scale or "1.000000 1.000000 1.000000"
            geometry = (
                "<geometry>\n"
                "          <mesh>\n"
                "            <uri>%s</uri>\n"
                "            <scale>%s</scale>\n"
                "          </mesh>\n"
                "        </geometry>" % (uri, scale_text))
            return re.sub(
                r"<geometry>.*?</geometry>", geometry, block, count=1, flags=re.S)
        return re.sub(r"(<uri>)[^<]+(</uri>)", r"\g<1>%s\2" % uri, block, count=1)

    updated = re.sub(r"<collision\b.*?</collision>", replace, text, count=1, flags=re.S)
    if updated == text and uri not in text:
        raise ValueError("collision uri not updated: %s" % sdf_path)
    with open(sdf_path, "w", encoding="utf-8") as handle:
        handle.write(updated)


def refresh_shell_collision_assets(models_root):
    """Write every generated model's shell mesh and aim its collision at it."""
    for visual_id in VISUAL_IDS:
        src = source_stl_path(visual_id, models_root)
        if os.path.isfile(src):
            write_shell_collision_mesh(
                src, os.path.join(os.path.dirname(src), "suitcase_shell.stl"))
    for _tier, _size, _mass, _catalog in iter_size_tiers():
        for visual_id in VISUAL_IDS:
            stl = sized_stl_path(visual_id, _tier, models_root)
            if not os.path.isfile(stl):
                continue
            write_shell_collision_mesh(
                stl, os.path.join(os.path.dirname(stl), "suitcase_shell.stl"))
            sdf_path = os.path.join(
                models_root, sized_model_name(visual_id, _tier), "model.sdf")
            _retarget_collision_uri(
                sdf_path, sized_shell_mesh_uri(visual_id, _tier))
    for model, package, scale in (
            ("suitcase_carryon", "suitcase_loafbrr", "0.550000 0.400000 0.250000"),
            ("suitcase_large", "suitcase_loafbrr", "0.800000 0.500000 0.320000"),
            ("suitcase_standard", "suitcase_vintage", "0.700000 0.450000 0.280000")):
        sdf_path = os.path.join(models_root, model, "model.sdf")
        if os.path.isfile(sdf_path):
            _retarget_collision_uri(
                sdf_path, "model://%s/meshes/suitcase_shell.stl" % package, scale)


def check_sized_assets(models_root, atol=1e-3):
    """Validate the sim-object contract for every registered tier.

    Returns a list of failure strings (empty = pass): each registered
    tier must have a model dir whose collision STL and visual DAE vertex
    extents equal the registered size, and the manifest on disk must
    equal :func:`sized_asset_records` exactly.
    """
    failures = []
    manifest_path = sized_suitcases_manifest_path(models_root)
    records = sized_asset_records(models_root)
    for tier, size, _mass, _catalog in iter_size_tiers():
        for visual_id in VISUAL_IDS:
            name = sized_model_name(visual_id, tier)
            stl = sized_stl_path(visual_id, tier, models_root)
            if name not in records:
                failures.append("%s: missing model dir" % name)
                continue
            extents = _stl_vertex_extents(stl)
            if any(abs(extents[k] - size[k]) > atol for k in range(3)):
                failures.append("%s: STL extents %s != registered %s" % (
                    name, [round(v, 4) for v in extents], list(size)))
            dae = os.path.join(os.path.dirname(stl), VISUAL_MESH_FILE)
            shell = os.path.join(os.path.dirname(stl), "suitcase_shell.stl")
            if not os.path.isfile(shell):
                failures.append("%s: missing collision shell" % name)
            else:
                shell_ext = _stl_vertex_extents(shell)
                expect, _offset = collision_bounds_without_soft_straps(stl)
                if any(abs(shell_ext[k] - expect[k]) > atol for k in range(3)):
                    failures.append("%s: shell extents %s != %s" % (
                        name, [round(v, 4) for v in shell_ext],
                        [round(v, 4) for v in expect]))
            sdf_path = os.path.join(models_root, name, "model.sdf")
            if os.path.isfile(sdf_path):
                import xml.etree.ElementTree as ET
                col = ET.parse(sdf_path).find(".//collision/geometry/mesh/uri")
                wanted = "model://%s/%s" % (name, SHELL_MESH_FILE)
                if col is None or col.text != wanted:
                    failures.append("%s: collision uri %s != %s" % (
                        name, None if col is None else col.text, wanted))
            if os.path.isfile(dae):
                dae_ext = _dae_vertex_extents(dae)
                if dae_ext is None:
                    failures.append("%s: DAE has no vertex array" % name)
                elif any(abs(sorted(dae_ext)[k] - sorted(size)[k]) > atol
                         for k in range(3)):
                    failures.append("%s: DAE extents %s != registered %s" % (
                        name, [round(v, 4) for v in dae_ext], list(size)))
    if os.path.isfile(manifest_path):
        on_disk = json.load(open(manifest_path))
        if on_disk != records:
            missing = sorted(set(records) - set(on_disk))
            stale = sorted(set(on_disk) - set(records))
            failures.append("manifest != records (missing=%s stale=%s"
                            "; run sync-manifest)" % (missing, stale))
    else:
        failures.append("manifest missing: %s" % manifest_path)
    return failures


def write_sized_suitcase_models(models_root):
    """Write supported pre-scaled pickup models and a measure_size manifest.

    Collision size is the scaled STL. Visual is the textured DAE at the
    same size. Catalog size, mass, and measure_size are unchanged.
    Spawn must not call this.
    """
    records = {}
    for visual_id in VISUAL_IDS:
        src = source_stl_path(visual_id, models_root)
        if not os.path.isfile(src):
            raise IOError("missing unit STL: %s" % src)
        for tier, size, mass_kg, catalog_id in iter_size_tiers():
            name = sized_model_name(visual_id, tier)
            dest_stl = sized_stl_path(visual_id, tier, models_root)
            write_scaled_stl(src, dest_stl, size)
            model_dir = os.path.join(models_root, name)
            _copy_texture_assets(visual_id, model_dir, models_root, size)
            measure = mesh_top_footprint(dest_stl)
            write_shell_collision_mesh(dest_stl, os.path.join(
                model_dir, SHELL_MESH_FILE))
            sdf = suitcase_sdf(
                name, size, mass_kg, visual_id,
                mesh_uri_override=sized_visual_mesh_uri(visual_id, tier),
                collision_uri_override=sized_shell_mesh_uri(visual_id, tier),
                mesh_already_scaled=True,
                visual_kind="mesh",
                use_mesh_material=True,
            )
            os.makedirs(model_dir, exist_ok=True)
            with open(os.path.join(model_dir, "model.sdf"), "w") as handle:
                handle.write(sdf)
            with open(os.path.join(model_dir, "model.config"), "w") as handle:
                handle.write(_model_config_xml(
                    name,
                    "Pre-scaled %s %s suitcase. Visual is textured "
                    "suitcase.dae. Collision is suitcase_shell.stl, the "
                    "same mesh without soft straps." % (visual_id, tier),
                ))
            records[name] = {
                "visual_id": visual_id,
                "tier": tier,
                "catalog_id": catalog_id,
                "size": [float(v) for v in size],
                "measure_size": [float(v) for v in measure],
                "mass_kg": float(mass_kg),
                "uri": sized_mesh_uri(visual_id, tier),
                "visual_uri": sized_visual_mesh_uri(visual_id, tier),
                "collision_uri": sized_shell_mesh_uri(visual_id, tier),
            }
    manifest_path = sized_suitcases_manifest_path(models_root)
    with open(manifest_path, "w") as handle:
        json.dump(records, handle, indent=2, sort_keys=True)
        handle.write("\n")
    return records


def load_sized_suitcases_manifest(models_root):
    """Return the baked measure_size map, or {} if the file is missing."""
    path = sized_suitcases_manifest_path(models_root)
    if not os.path.isfile(path):
        return {}
    with open(path, "r") as handle:
        data = json.load(handle)
    return data if isinstance(data, dict) else {}
