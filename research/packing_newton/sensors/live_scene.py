"""N04 shared actual-mesh sensor renderer for recorded Newton states.

Casts Embree (Open3D) rays against the exact meshes the PR09c world
simulated: the ULD assembly, floor, pickup platform and pedestal are static
scenes built once; robot link groups, the textured carryon and the two URDF
box collisions move by per-state rigid ray transforms, so no scene is
rebuilt per step. ``state`` is one parsed step record: ``pose`` is
the carryon in container_link, ``base_fk`` are elfin_base_link-relative
link poses. Textures follow research/newton_scene/cell_rays.py: real
suitcase.png on the carryon, flat palette colours elsewhere. First returns
only; this never authorizes motion.
"""
from copy import copy
from functools import partial
import io
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import open3d as o3d
import trimesh
import yaml

from . import live_mesh

RELEASE = "ccb210944d58e02b5c21e0f40495553494888bc79d49e93bad18a9716e6d2f17"
SURFACE = "42ba76f762c1e21c94c3c46cc241f66518999a904616792017085c7e5d9d63fb"
ROLES_PIN = "ab4f64e85aae7f6fdfd1f343925277bade8bde8ae200015d80a8e62391e3037a"
SCENE_CALIBRATION = "scene/scene_tf_deploy_update.yaml"
CARRYON_TEXTURE = "carryon/render.npz"
COLORS = {
    "carryon": [225, 150, 40],
    "uld": [90, 174, 196],
    "robot": [196, 113, 127],
    "pedestal": [90, 102, 123],
    "pickup_platform": [147, 159, 169],
    "camera_link": [239, 83, 80],
    "mid360_mount_frame": [239, 83, 80],
    "miss": [24, 30, 45],
}


def select_chart(ids, bary, mapping):
    """Chart choice per hit. Identical to research/newton_scene/carryon_surface."""
    starts = np.searchsorted(mapping["face"], ids)
    ends = np.searchsorted(mapping["face"], ids, side="right")
    best = np.full(len(ids), -np.inf)
    selected = starts.copy()
    for offset in range((ends - starts).max(initial=0)):
        active = np.flatnonzero(starts + offset < ends)
        candidate = starts[active] + offset
        w = np.einsum("ij,ijk->ik", bary[active], mapping["weights"][candidate])
        score = w.min(1)
        update = score > best[active]
        selected[active[update]] = candidate[update]
        best[active[update]] = score[update]
    return selected


def texture_pixels(ids, uvs, mapping):
    """RGB lookup for carryon hits with the frozen DAE-to-STL chart mapping."""
    bary = np.column_stack([1.0 - uvs.sum(1), uvs])
    selected = select_chart(ids, bary, mapping)
    uv = np.einsum("ij,ijk->ik", bary, mapping["uv"][selected])
    h, w = mapping["texture"].shape[:2]
    x, y = np.floor(uv * [w, h]).astype(int).T
    return mapping["texture"][(-1 - y) % h, x % w]


def _scene(mesh):
    scene = o3d.t.geometry.RaycastingScene()
    scene.add_triangles(
        o3d.core.Tensor(np.asarray(mesh.vertices, dtype=np.float32)),
        o3d.core.Tensor(np.asarray(mesh.faces, dtype=np.uint32)),
    )
    return scene


def _cast(scene, origins, directions):
    rays = np.hstack([origins, directions]).astype(np.float32)
    return scene.cast_rays(o3d.core.Tensor(rays))


class _Part:
    """One rigid piece; BVH built once, rays transformed per state.

    ``pose`` is None for static pieces, else state -> world transform.
    """

    def __init__(self, name, mesh, color, pose=None):
        self.name = name
        self.color = np.array(color, dtype=np.uint8)
        self.pose = pose
        self.bounds = np.asarray(mesh.bounds)
        self.scene = _scene(mesh)
        self.count = len(mesh.faces)


class LiveScene:
    """Sensor-first-return renderer bound to one Newton asset package root."""

    dynamic = False

    def __init__(self, assets, fixture=None, run=None, *, precision=False):
        assets = Path(assets)
        if (fixture is None) == (run is None):
            raise ValueError("exactly one of fixture or run is required")
        self.run = Path(fixture) if fixture is not None else Path(run)
        self.root = assets
        release = json.loads(live_mesh.checked_bytes(
            self.root / "release.json", RELEASE))
        if not release["passed"] or release["n01_candidate_sha256"] != ROLES_PIN:
            raise ValueError("wrong N02 release")
        pins = release["evidence_sha256"]
        report = json.loads(live_mesh.checked_bytes(
            self.root / "fk/report.json", pins["fk/report.json"]))
        urdf_bytes = live_mesh.checked_bytes(
            self.root / "fk/scene.urdf", pins["fk/scene.urdf"])
        manifest = json.loads(live_mesh.checked_bytes(
            self.root / "robot/manifest.json", release["s20_manifest_sha256"]))
        scene_yaml = yaml.safe_load(live_mesh.checked_bytes(
            self.root / SCENE_CALIBRATION, report["scene_sha256"]))
        hello = json.loads((self.run / "hello.json").read_bytes())
        platform = json.loads(live_mesh.checked_bytes(
            self.run / "platform.json", hello["platform_sha256"]))
        if hello["release"] != RELEASE or platform["n02_sha256"] != RELEASE:
            raise ValueError("run fixture pins a different release")
        if platform["parent_sha256"] != release["n01_candidate_sha256"]:
            raise ValueError("run fixture pins a different candidate")
        self.dynamic = platform.get("until_saturation") is True
        if (hello.get("until_saturation", False) is not self.dynamic or
                self.dynamic and (hello["bodies"] != 1 or "poses" in platform)):
            raise ValueError("inconsistent sensor roster")
        self._check_static_frames(report["frames"], scene_yaml, platform)

        self.base = np.asarray(report["frames"]["elfin_base_link"])
        self.container = np.asarray(report["frames"]["container_link"])
        self._load_texture(self.root / CARRYON_TEXTURE, SURFACE)
        xml = ET.fromstring(urdf_bytes)
        self.precision = precision
        if precision:
            from numba import get_num_threads, set_num_threads
            from .live_fk import EndpointFK
            # Respect the worker's four-thread budget, including Numba's pool.
            set_num_threads(min(4, get_num_threads()))
            self.endpoint_fk = EndpointFK(xml)
        self._load_sensors(xml)
        self._build(manifest, platform, scene_yaml, xml)

    def _check_static_frames(self, frames, scene_yaml, platform):
        container = live_mesh.rpy_matrix(
            *[[float(v) for v in row[key]] for row in scene_yaml["static_transforms"]
              if row["child"] == "container_link" for key in ("translation", "rotation_rpy")])
        for label, other in (("fk report", frames["container_link"]),
                             ("fixture", platform["world_from_container"])):
            if not np.allclose(container, np.asarray(other), atol=1e-5, rtol=0):
                raise ValueError(f"container frame mismatch against {label}")

    def _load_sensors(self, xml):
        camera = xml.find(".//sensor[@name='d435']/camera")
        lens = camera.find("lens/intrinsics")
        self.height = int(camera.findtext("image/height"))
        self.width = int(camera.findtext("image/width"))
        self.near = float(camera.findtext("clip/near"))
        self.far = float(camera.findtext("clip/far"))
        self.intrinsics = dict(
            fx=float(lens.findtext("fx")), fy=float(lens.findtext("fy")),
            cx=float(lens.findtext("cx")), cy=float(lens.findtext("cy")))
        lidar = xml.find(".//sensor[@name='mid360s']/lidar")
        self.range_resolution = float(lidar.findtext("range/resolution"))
        if not np.isfinite(self.range_resolution) or self.range_resolution <= 0:
            raise ValueError("invalid Livox range resolution")
        self.scan_range = (float(lidar.findtext("range/min")),
                           float(lidar.findtext("range/max")))

    def _load_texture(self, path, expected):
        with np.load(io.BytesIO(live_mesh.checked_bytes(path, expected)),
                     allow_pickle=False) as data:
            self.mapping = dict(data)
        if self.mapping["texture"].ndim != 3 or self.mapping["texture"].dtype != np.uint8:
            raise ValueError("invalid texture mapping")

    def _part_pose(self, state, link, offset=None):
        links = state.get("base_fk")
        if not isinstance(links, dict) or link not in links:
            raise ValueError(f"state has no base_fk pose for {link}")
        pose = self.base @ np.asarray(links[link], dtype=float)
        if offset is not None:
            pose = pose @ offset
        return pose

    def _robot_pose(self, link, offset):
        def pose(state):
            return self._part_pose(state, link, offset)
        return pose

    def _build(self, manifest, platform, scene_yaml, xml):
        part_type = _Part
        if self.precision:
            from .live_bvh import DoublePart
            part_type = DoublePart
        digest = platform["sha256"]
        uld_paths, platform_path = platform["uld"][:-1], platform["uld"][-1]
        if Path(platform_path).name != "pickup_platform.stl":
            raise ValueError("fixture platform mesh missing")
        static = [live_mesh.load(Path(p), digest[p]) for p in uld_paths]
        static_mesh = live_mesh.merge(static).apply_transform(self.container)
        self._parts = [part_type("uld", static_mesh, COLORS["uld"])]

        platform_mesh = live_mesh.load(Path(platform_path), digest[platform_path]).apply_transform(self.container)
        self._parts.append(part_type(
            "pickup_platform", platform_mesh, COLORS["pickup_platform"]))

        pedestal = scene_yaml["pedestal"]
        pedestal_mesh = live_mesh.box(
            pedestal["size"],
            np.asarray(pedestal["translation"], dtype=float)
            + [0.0, 0.0, pedestal["size"][2] / 2],
            pedestal["rotation_rpy"])
        self._parts.append(part_type("pedestal", pedestal_mesh, COLORS["pedestal"]))

        cargo_path = Path(platform["cargo"])
        bag = live_mesh.load(cargo_path, digest[str(cargo_path)])
        for key in ("vertices", "faces"):
            if not np.array_equal(self.mapping[key], getattr(bag, key)):
                raise ValueError("texture and collision triangles differ")
        carryon = trimesh.Trimesh(
            self.mapping["vertices"], self.mapping["faces"], process=False)

        self._carryon_index = len(self._parts)
        self._carryon_parts = [self._carryon_index]
        self._parts.append(part_type("carryon-0", carryon, COLORS["carryon"],
                                     pose=partial(self._carryon_pose, 0)))
        if not self.dynamic:
            self._ensure_parts(len(platform.get("instances") or ["carryon-0"]))

        for index, (uri, entry) in enumerate(manifest["assets"].items()):
            offset = np.asarray(entry["link_from_mesh"], dtype=float)
            pieces = [live_mesh.load(self.root / "robot" / item["file"], item["sha256"])
                      for item in entry["files"]]
            group = live_mesh.merge(pieces)
            self._parts.append(part_type(
                f"robot-{index}", group, COLORS["robot"],
                pose=self._robot_pose(entry["link"], offset)))

        for link in xml.findall("link"):
            for collision in link.findall("collision"):
                box = collision.find("geometry/box")
                if box is None:
                    continue
                origin = collision.find("origin")
                origin = origin if origin is not None else ET.Element("origin")
                xyz = np.array(origin.get("xyz", "0 0 0").split(), dtype=float)
                rpy = np.array(origin.get("rpy", "0 0 0").split(), dtype=float)
                name = link.get("name")
                if name not in ("camera_link", "mid360_mount_frame"):
                    raise ValueError(f"unexpected box collision on {name}")
                mesh = live_mesh.box(np.array(box.get("size").split(), dtype=float),
                                     xyz, rpy)
                self._parts.append(part_type(
                    name, mesh, COLORS[name], pose=self._robot_pose(name, np.eye(4))))

    def _carryon_pose(self, index, state):
        rows = state.get("bodies")
        values = np.asarray(state["pose"] if rows is None else rows[index][:7], dtype=float)
        if values.shape != (7,) or not np.isfinite(values).all():
            raise ValueError("invalid carryon pose")
        pose = live_mesh.quat_matrix(values[3:])
        pose[:3, 3] = values[:3]
        return self.container @ pose

    def _ensure_parts(self, size):
        for index in range(len(self._carryon_parts), size):
            part = copy(self._parts[self._carryon_parts[0]])
            part.name = f"carryon-{index}"
            part.pose = partial(self._carryon_pose, index)
            self._carryon_parts.append(len(self._parts))
            self._parts.append(part)

    def visible_carryons(self, states):
        capacity = len(self._carryon_parts)
        if not self.dynamic and capacity <= 1:
            return [capacity] * len(states)
        visible = []
        for state in states:
            generation = state["arrival"]["generation"]
            if type(generation) is not int or not 0 < generation < 2**31 or generation % 2 != 1:
                raise ValueError("invalid staged motion generation")
            count = (generation + 1) // 2
            size = count if self.dynamic else capacity
            if (count > size or len(state["bodies"]) != size
                    or visible and count - visible[-1] not in (0, 1)):
                raise ValueError("invalid staged motion roster")
            visible.append(count)
        if self.dynamic:
            self._ensure_parts(visible[-1])
        return visible

    def _cast_all(self, state, pos, directions, near, far):
        """First-return euclidean range per ray plus per-part hit records."""
        unit = directions.astype(float)
        origins = pos + near * unit
        ends = pos + far * unit
        box_lo = np.minimum(origins, ends).min(axis=0)
        box_hi = np.maximum(origins, ends).max(axis=0)
        visible, = self.visible_carryons([state])
        best = np.full(len(unit), np.inf)
        winner = np.full(len(unit), len(self._parts), dtype=np.int64)
        answers = {}

        def consider(t, index):
            closer = t < best
            best[closer] = t[closer]
            winner[closer] = index

        parked = self._carryon_parts[visible:]
        for index, part in enumerate(self._parts):
            if index in parked:
                continue
            if part.pose is not None:
                pose = part.pose(state)
                lo, hi = live_mesh.world_bounds(part.bounds, pose)
                if np.any(lo > box_hi) or np.any(hi < box_lo):
                    continue
                origins_i = (origins - pose[:3, 3]) @ pose[:3, :3]
                dirs_i = unit @ pose[:3, :3]
            else:
                origins_i, dirs_i = origins, unit
            answer = _cast(part.scene, origins_i, dirs_i)
            answers[index] = answer
            consider(answer["t_hit"].numpy().astype(np.float64), index)
        return best, winner, origins, answers

    def camera(self, state):
        """(rgb uint8 HxWx3, z-depth float32 metres HxW, K 3x3) at this state."""
        pose = self._part_pose(state, "camera_depth_optical_frame")
        y, x = np.indices((self.height, self.width))
        plane = np.stack(
            [(x - self.intrinsics["cx"]) / self.intrinsics["fx"],
             (y - self.intrinsics["cy"]) / self.intrinsics["fy"],
             np.ones_like(x, dtype=float)], axis=2)
        norms = np.linalg.norm(plane, axis=2)
        z_factor = 1.0 / norms
        dirs_world = (plane / norms[..., None]).reshape(-1, 3) @ pose[:3, :3].T
        best, winner, _, answers = self._cast_all(
            state, pose[:3, 3], dirs_world, self.near * norms.reshape(-1, 1), self.far * norms.reshape(-1, 1))
        z_depth = self.near + best * z_factor.reshape(-1)
        z_depth[~np.isfinite(best)] = np.inf
        z_depth[z_depth > self.far] = np.inf
        depth = z_depth.reshape(self.height, self.width).astype(np.float32)

        rgb = np.tile(np.array(COLORS["miss"], dtype=np.uint8), (best.size, 1))
        hit = np.isfinite(z_depth)
        for index, part in enumerate(self._parts):
            mask = hit & (winner == index)
            if not mask.any():
                continue
            rgb[mask] = part.color
        for index in self._carryon_parts:
            textured = hit & (winner == index)
            if not textured.any():
                continue
            answer = answers[index]
            ids = answer["primitive_ids"].numpy()[textured].astype(np.int64)
            uvs = answer["primitive_uvs"].numpy()[textured].astype(float)
            rgb[textured] = texture_pixels(ids, uvs, self.mapping)
        rgb[~hit] = COLORS["miss"]
        k = np.array([[self.intrinsics["fx"], 0.0, self.intrinsics["cx"]],
                      [0.0, self.intrinsics["fy"], self.intrinsics["cy"]],
                      [0.0, 0.0, 1.0]])
        return rgb.reshape(self.height, self.width, 3), depth, k

    def scan(self, state, rays):
        """Livox-frame Nx3 float32 points (inf on miss) for unit directions."""
        dirs = np.asarray(rays, dtype=float)
        if dirs.ndim != 2 or dirs.shape[1] != 3 or not np.isfinite(dirs).all():
            raise ValueError("rays must be finite Nx3 directions")
        lengths = np.linalg.norm(dirs, axis=1)
        if np.any(lengths <= 0):
            raise ValueError("zero-length ray")
        unit = dirs / lengths[:, None]
        pose = self._part_pose(state, "livox_frame")
        near, far = self.scan_range
        best, _, _, _ = self._cast_all(state, pose[:3, 3], unit @ pose[:3, :3].T, near, far)
        ranges = near + best
        ranges[~np.isfinite(best)] = np.inf
        ranges[ranges > far] = np.inf
        points = np.full(unit.shape, np.inf, dtype=np.float32)
        valid = np.isfinite(ranges)
        # Quantize the first return along the beam, never the individual axes.
        # Clip before rounding so a miss cannot become a hit at the far plane.
        distances = np.rint(ranges[valid] / self.range_resolution) * self.range_resolution
        points[valid] = unit[valid] * distances[:, None]
        return points

    def scan_motion(self, states, rays, positions):
        """Batch one frame per mesh. Positions are fractional indices into states."""
        position = np.asarray(positions, dtype=float)
        unit = np.asarray(rays, dtype=float)
        if (len(states) < 2 or position.ndim != 1 or unit.shape != (len(position), 3)
                or not len(position) or not np.isfinite(position).all()
                or np.any((position < 0) | (position >= len(states)-1))):
            raise ValueError("invalid motion rays")
        if getattr(self, "precision", False):
            from .live_motion import cast_interval, project, unit_directions
            if len(states) != 2:
                raise ValueError("precision scans require one measured interval")
            unit = unit_directions(unit)
            best = cast_interval(self, [self.endpoint_fk(s) for s in states], unit, position)
            return project(unit, best, *self.scan_range, self.range_resolution)
        if not np.isfinite(unit).all() or np.any(np.linalg.norm(unit, axis=1) == 0):
            raise ValueError("invalid motion rays")
        unit = unit / np.linalg.norm(unit, axis=1)[:, None]
        if len(states) == 2:
            from .live_motion import cast_interval
            best = cast_interval(self, states, unit, position)
        else:
            best = self._multi_interval(states, unit, position)
        near, far = self.scan_range
        valid = (best >= near) & (best <= far)
        returns = np.full(unit.shape, np.inf, dtype=np.float32)
        distances = np.rint(best[valid] / self.range_resolution) * self.range_resolution
        returns[valid] = unit[valid] * distances[:, None]
        return returns

    def _multi_interval(self, states, unit, position):
        from scipy.spatial.transform import Rotation

        index = position.astype(np.int64)
        counts = self.visible_carryons(states)
        if self.dynamic:
            from .live_motion import cast_interval
            best = np.empty(len(position))
            for i in np.unique(index):
                selected = index == i
                best[selected] = cast_interval(self, states[i:i+2], unit[selected], position[selected]-i)
            return best
        f = (position-index)[:, None]

        def interpolate(poses,selected=slice(None)):
            transforms = np.asarray(poses)
            idx, fraction = index[selected], f[selected]
            if np.all(transforms == transforms[0]):
                return Rotation.from_matrix(transforms[0, :3, :3]), transforms[0, :3, 3]
            rotations = Rotation.from_matrix(transforms[:, :3, :3])
            relative = (rotations[:-1].inv() * rotations[1:]).as_rotvec()
            xyz = transforms[:, :3, 3]
            origins = xyz[idx] + fraction * (xyz[idx+1] - xyz[idx])
            return rotations[idx] * Rotation.from_rotvec(fraction * relative[idx]), origins

        sensor, origin = interpolate([self._part_pose(s, "livox_frame") for s in states])
        directions = sensor.apply(unit)
        origin = np.broadcast_to(origin, directions.shape)
        best = np.full(len(f), np.inf)
        # Staged arrivals become visible at their measured step, never earlier.
        visible = np.asarray(counts)[index]
        for part_index,part in enumerate(self._parts):
            if part.name == "mid360_mount_frame":
                continue
            poses = None if part.pose is None else np.stack([part.pose(s) for s in states])
            # Reject only rays outside a conservative sphere. A translating part
            # uses its frame origin so its bound remains valid through rotation.
            lower, upper = part.bounds
            if poses is None or np.all(poses == poses[0]):
                center = (lower+upper)*.5
                if poses is not None:
                    center = poses[0,:3,:3] @ center + poses[0,:3,3]
                radius = np.linalg.norm(upper-lower)*.5
            else:
                translations = poses[:,:3,3]
                center = translations[index] + f*(translations[index+1]-translations[index])
                radius = np.linalg.norm(np.maximum(np.abs(lower),np.abs(upper)))
            delta = center - origin
            dot = np.einsum("ij,ij->i",delta,directions)
            norm2 = np.einsum("ij,ij->i",delta,delta)
            # _cast converts the rays to float32. Expand at grazing incidence.
            radius = radius + 32*np.finfo(np.float32).eps*(1.+np.sqrt(norm2)+radius)
            possible = norm2-np.maximum(0.,dot)**2 <= radius**2
            if part_index in self._carryon_parts:
                possible &= visible > self._carryon_parts.index(part_index)
            if not possible.any():
                continue
            pos, dirs = origin[possible], directions[possible]
            if poses is not None:
                rotation, center = interpolate(poses,possible)
                pos = rotation.apply(pos-center,inverse=True)
                dirs = rotation.apply(dirs,inverse=True)
            hit = _cast(part.scene,pos,dirs)["t_hit"].numpy()
            best[possible] = np.minimum(best[possible],hit)
        return best

    def states(self, sequence):
        """Parsed step records by one-based seq."""
        from luggage_newton.step_trace import iter_steps
        rows = {}
        for row in iter_steps(self.run):
            if row.get("kind") == "state" and row.get("seq") in sequence:
                rows[row["seq"]] = row
        missing = sorted(set(sequence) - rows.keys())
        if missing:
            raise ValueError(f"missing states {missing}")
        return rows


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("assets", type=Path, help="Newton asset package root")
    parser.add_argument("--run", type=Path, required=True,
                        help="run directory with step trace, hello.json and platform.json")
    args = parser.parse_args()
    scene = LiveScene(args.assets, run=args.run)
    state = scene.states({1})[1]
    rgb, depth, k = scene.camera(state)
    from PIL import Image
    Image.fromarray(rgb).save("/tmp/n04-camera.png")
    grey = np.zeros_like(depth, dtype=np.uint8)
    finite = np.isfinite(depth)
    grey[finite] = np.clip(255.0 * depth[finite] / scene.far, 0, 255)
    Image.fromarray(grey).save("/tmp/n04-depth.png")
    angles = np.linspace(-np.pi, np.pi, 96)
    elevations = np.linspace(-0.12217305, 0.90757121, 32)
    az, el = np.meshgrid(angles, elevations)
    rays = np.stack([np.cos(az) * np.cos(el), np.sin(az) * np.cos(el), np.sin(el)], axis=2).reshape(-1, 3)
    points = scene.scan(state, rays)
    print("rgb", rgb.shape, rgb.dtype, "depth", depth.shape, float(np.isfinite(depth).mean()), "K", k.tolist())
    print("scan", points.shape, "hits", int(np.isfinite(points[:, 0]).sum()))
