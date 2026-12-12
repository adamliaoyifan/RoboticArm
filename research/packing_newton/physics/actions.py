"""Read only the frozen C2 offline handoff. Coordinates are absolute in container_link."""

import hashlib
import json
import math
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np

from ..device import Rejection


FIXTURES_SHA256 = "7bea8aa47bbf4bf44793d97bd3a3b16312eed1b8b975f80b5bd2df9299f53ab8"
HZ = 240
STEPS = 5 * HZ
Vec3 = tuple[float, float, float]
Quat = tuple[float, float, float, float]


@dataclass(frozen=True)
class Hull:
    geometry_hash: str
    # Inward unit normal n, offset d. Interior points p satisfy n.p + d >= 0.
    planes: tuple[tuple[float, float, float, float], ...]

    @classmethod
    def from_descriptor(cls, scene: dict):
        x, y = scene["length"] / 2, scene["width"] / 2
        floor = scene["floor_z"]
        cut = scene["chamfer"]
        dz, dy = cut["wall_z"] - floor, cut["wall_y"] - cut["floor_y"]
        length = math.hypot(dz, dy)
        slope = (0., -dz / length, dy / length, (cut["floor_y"] * dz - floor * dy) / length)
        return cls(scene["geometry_hash"], (
            (0., 0., 1., -floor), (0., 0., -1., scene["ceiling_z"]),
            (1., 0., 0., x), (-1., 0., 0., x),
            (0., 1., 0., y), (0., -1., 0., y), slope,
        ))


@dataclass(frozen=True)
class Box:
    name: str
    dimensions: Vec3
    mass_kg: float
    friction: float


@dataclass(frozen=True)
class Pose:
    center_container: Vec3
    quaternion_xyzw_container: Quat

    def vector(self):
        return self.center_container + self.quaternion_xyzw_container


@dataclass(frozen=True)
class ToolSample:
    t_s: float
    center_container: Vec3


@dataclass(frozen=True)
class Action:
    layout: str
    name: str
    expected: str
    hull: Hull
    boxes: tuple[Box, ...]  # Old objects in fixture order, then the released body.
    old: tuple[Pose, ...]
    target: Pose
    tool_offset_body: Vec3
    tool_path: tuple[ToolSample, ...]
    next_target: tuple[Box, Pose] | None

    def shifted(self, dx_m: float, dy_m: float):
        if not math.isfinite(dx_m) or not math.isfinite(dy_m):
            raise ValueError("non-finite release displacement")
        path = []
        for sample in self.tool_path:
            x, y, z = sample.center_container
            path.append(ToolSample(sample.t_s, (x + dx_m, y + dy_m, z)))
        return replace(self, tool_path=tuple(path))

    def attachment(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Return sampled tool xyz, attached xyz + xyzw and terminal release velocity."""
        times = [s.t_s for s in self.tool_path]
        positions = np.asarray([s.center_container for s in self.tool_path])
        ticks = np.arange(round(times[-1] * HZ) + 1) / HZ
        tool = np.column_stack([np.interp(ticks, times, axis) for axis in positions.T])
        q = self.target.quaternion_xyzw_container
        rotated = rotation(np.asarray(q)) @ self.tool_offset_body
        attached = np.column_stack((tool - rotated, np.tile(q, (len(tool), 1))))
        velocity = (positions[-1] - positions[-2]) / (times[-1] - times[-2])
        return tool, attached, velocity


def rotation(q: np.ndarray) -> np.ndarray:
    """XYZW to local-to-container rotation matrix, preserving leading axes."""
    q = np.asarray(q, dtype=float)
    x, y, z, w = np.moveaxis(q / np.linalg.norm(q, axis=-1, keepdims=True), -1, 0)
    return np.stack((
        1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w),
        2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w),
        2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y),
    ), axis=-1).reshape(q.shape[:-1] + (3, 3))


def angle_deg(a, b) -> np.ndarray:
    a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    cos_half = np.abs(np.sum(a * b, axis=-1)) / (np.linalg.norm(a, axis=-1) * np.linalg.norm(b, axis=-1))
    return np.degrees(2 * np.arccos(np.clip(cos_half, 0., 1.)))


def _fitted(path: Path, case: dict, scene: dict) -> dict:
    raw = path.read_bytes()
    if hashlib.sha256(raw).hexdigest() != case["reconstruction_sha256"]:
        raise Rejection("reconstruction_hash", str(path))
    record = json.loads(raw)
    source = record["source"]
    objects = record["objects"]
    old = case["reference"]["old_boxes"]
    if (record["schema"] != "packing.reconstruction.v1" or record["frame_id"] != "container_link"
            or source["world_from_container"] != scene["world_from_container"]
            or source["scan_sha256"] != case["input_sha256"]["scan_hash"]
            or source["gauge_sha256"] != case["input_sha256"]["gauge_hash"]
            or set(objects) != {row["id"] for row in old}):
        raise Rejection("reconstruction_source", str(path))
    return objects


def _check_fit(row: dict, fitted: dict, nominal: dict):
    for key, size in (("dimensions", 3), ("center_container", 3), ("quaternion_xyzw_container", 4)):
        data = np.asarray(fitted[key], dtype=float)
        if data.shape != (size,) or not np.isfinite(data).all():
            raise Rejection("fit_invalid", row["id"])
    q = fitted["quaternion_xyzw_container"]
    if (abs(np.linalg.norm(q) - 1) > 1e-6
            or angle_deg(q, row["quaternion_xyzw_container"]) > 0.01
            or np.linalg.norm(np.subtract(fitted["center_container"], row["center_container"])) > 0.0001
            or np.max(np.abs(np.subtract(fitted["dimensions"], nominal["dimensions"]))) > 0.0001):
        raise Rejection("fit_out_of_bounds", row["id"])


def load_actions(manifest: Path) -> tuple[Action, ...]:
    raw = manifest.read_bytes()
    if hashlib.sha256(raw).hexdigest() != FIXTURES_SHA256:
        raise Rejection("manifest_mismatch", "expected the pinned C2 offline input.json")
    spec = json.loads(raw)
    receipt = json.loads(manifest.with_name("result.json").read_bytes())
    cases = {case["case_id"]: case for case in receipt["cases"]}
    if (receipt["scope"] != "C2-OFFLINE" or receipt["passed"] is not True
            or receipt["manifest_sha256"] != FIXTURES_SHA256 or len(cases) != len(receipt["cases"])):
        raise Rejection("c2_receipt", str(manifest))
    hull = Hull.from_descriptor(spec["scene"]["geometry_descriptor"])

    def box(name: str, kind: str, dimensions=None):
        nominal = spec["bodies"][kind]
        return Box(name, tuple(dimensions or nominal["dimensions"]), nominal["mass_kg"], nominal["friction"])

    actions = []
    for layout, fixture in spec["fixtures"].items():
        case = cases.get(layout)
        control = layout in ("F4", "F5")
        if (not case or case["status"] != "pass" or case["reference"] != fixture
                or case["kind"] != ("physics_input" if control else "synthetic_reconstruction")):
            raise Rejection("c2_case", layout)
        bodies, old = [], []
        objects = {} if control else _fitted(
            manifest.parent / layout / "reconstruction.json", case, spec["scene"])
        for row in fixture["old_boxes"]:
            source = row
            if not control:
                obj = objects[row["id"]]
                if obj["status"] != "fitted":
                    raise Rejection("fit_missing", row["id"])
                source = obj["rigid_body"]
                _check_fit(row, source, spec["bodies"][row["body"]])
            bodies.append(box(row["id"], row["body"], source.get("dimensions")))
            old.append(Pose(tuple(source["center_container"]), tuple(source["quaternion_xyzw_container"])))
        bodies.append(box("new", fixture["new_body"]))
        following = None
        if "next_body" in fixture:
            following = (box("next", fixture["next_body"]), Pose(
                tuple(fixture["next_target_center_container"]), tuple(fixture["next_quaternion_xyzw_container"])))
        for row in fixture["actions"]:
            path = tuple(ToolSample(s["t_s"], tuple(s["center_container"])) for s in row["tool_path"])
            target = Pose(tuple(row["target_center_container"]), tuple(row["quaternion_xyzw_container"]))
            actions.append(Action(layout, row["id"], row["expected"], hull, tuple(bodies), tuple(old),
                                  target, tuple(fixture["tool_offset_body"]), path, following))
    return tuple(actions)
