"""Check measured moving geometry against the pinned N02 triangle inventory."""
from hashlib import sha256
from itertools import combinations
import json
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from .control_audit import load, require


def surfaces(root, report):
    view = "pickup_observe_sim"
    model = load(root/"model.json")
    with np.load(root/"world_mesh.npz") as data:
        triangles = data["vertices"][data["faces"]]
    require(sha256(triangles.tobytes()).hexdigest() == model["snapshots"][view]["world_sha256"],
            "wrong surface inventory")
    parts = model["triangles_by_shape"]
    require(sum(parts.values()) == len(triangles) and len(parts) == 90, "incomplete geometry")
    initial = report["views"][view]["world_from_link"]
    groups = {}
    start = 0
    for name, count in parts.items():
        label = name.split("/")[0]
        if label.startswith("uld-"):
            label = "uld"
        groups.setdefault(label, []).append(triangles[start:start+count])
        start += count
    for label, blocks in groups.items():
        points = np.concatenate(blocks).reshape(-1, 3).astype(float)
        if label in initial:
            inverse = np.linalg.inv(initial[label])
            points = points @ inverse[:3, :3].T + inverse[:3, 3]
        elif label == "carryon":
            platform = np.asarray(report["frames"]["pickup_platform_link"])
            points = (points - platform[:3, 3]) @ platform[:3, :3]
            points[:, 2] -= (points[:, 2].min() + points[:, 2].max()) / 2
        yield label, points


def checked_pairs(labels, links, disabled, tools):
    pairs = []
    for a, b in combinations(labels, 2):
        if a not in links and b not in links:
            continue
        if {a,b} == {"elfin_base", "pedestal"} or frozenset((a,b)) in disabled:
            continue
        pairs.append((a,b))
    coverage = {frozenset(p) for p in pairs}
    require(len(tools) == 24 and all(frozenset(p) in coverage for p in tools), "missing tool pair")
    return pairs


def intersection_point(first, second):
    """Find a shared triangle point from two nonnegative barycentric triples."""
    from scipy.optimize import linprog

    matrix = np.vstack([np.column_stack((np.transpose(first), -np.transpose(second))),
                        [1, 1, 1, 0, 0, 0], [0, 0, 0, 1, 1, 1]])
    target = np.array([0., 0., 0., 1., 1.])
    result = linprog(np.zeros(6), A_eq=matrix, b_eq=target,
                     options={"primal_feasibility_tolerance": 1e-10})
    require(result.success and np.max(abs(matrix @ result.x - target)) < 1e-9,
            "motion collision without a verified intersection point")
    return result.x[:3] @ first


class MeshDistances:
    def __init__(self, geometry, pairs):
        import newton_distance
        self.objects = {}
        self.labels = list(geometry)
        self.indices = np.array([[self.labels.index(a),self.labels.index(b)] for a,b in pairs])
        self.pairs = pairs
        self.prior = {}
        self.winner = None
        self.centre = []
        self.half = []
        for key, points in geometry.items():
            lo, hi = points.min(0), points.max(0)
            self.centre.append((hi+lo)/2)
            self.half.append((hi-lo)/2)
            mesh = np.ascontiguousarray(points, dtype=float)
            mesh.flags.writeable = False
            self.objects[key] = newton_distance.Tree(mesh)
        self.centre = np.asarray(self.centre)
        self.radius = np.linalg.norm(self.half, axis=1)

    def lower_bound(self, idx, relative, centre):
        if idx not in self.prior:
            return 0.
        last, previous, distance = self.prior[idx]
        shift = np.linalg.norm(centre - previous)
        # The Frobenius norm bounds the displacement of every point about the box centre.
        turn = np.linalg.norm(relative - last) * self.radius[self.indices[idx, 1]]
        return distance - shift - turn

    def closest(self, poses, *, cargo_incumbent=None, path_minimum=None):
        """Bound by a previous path minimum, or reuse non-cargo pairs at the same pose."""
        import newton_distance
        frame = np.stack([poses.get(label, np.eye(4)) for label in self.labels])
        rot = Rotation.from_matrix(frame[:,:3,:3]).as_matrix()
        centres = np.einsum("ijk,ik->ij", rot, self.centre) + frame[:,:3,3]
        extent = np.einsum("ijk,ik->ij", np.abs(rot), self.half)
        a,b = self.indices.T
        gap = np.abs(centres[a]-centres[b]) - extent[a] - extent[b]
        lower = np.linalg.norm(np.maximum(0.,gap),axis=1)
        closest = cargo_incumbent if path_minimum is None else path_minimum
        best = np.inf if closest is None else closest['gap_m']
        if self.winner is not None:
            lower[self.winner] = -1.
        for idx in np.argsort(lower):
            if lower[idx] > best + 1e-12:
                break
            first,second = self.pairs[idx]
            if cargo_incumbent is not None and 'carryon' not in (first, second):
                # Already checked with identical transforms on this step.
                continue
            left, right = a[idx], b[idx]
            origin = frame[left, :3, 3]
            rotation = rot[left]
            relative = rotation.T @ rot[right]
            offset = rotation.T @ (frame[right, :3, 3] - origin)
            centre = relative @ self.centre[right] + offset
            if self.lower_bound(idx, relative, centre) > best + 1e-12:
                continue
            # A capped query still certifies a lower bound for subsequent samples.
            d, p, q = newton_distance.distance(
                self.objects[first], self.objects[second], relative.tolist(),
                offset.tolist(), best + .01)
            self.prior[idx] = relative, centre, d
            require(np.isfinite(d), "nonfinite mesh distance")
            if d < best:
                if d == 0:
                    p = q = intersection_point(p, q)
                self.winner = idx
                best = d
                closest = dict(pair=[first,second], gap_m=d,
                               points=[(rotation @ v + origin).tolist() for v in (p, q)])
                if best <= 0:
                    break
        return closest


def movement_scene(root, report, names, tools):
    disabled = {frozenset((e.get("link1"),e.get("link2")))
                for e in ET.parse(root/"fk/scene.srdf").findall("disable_collisions")}
    geometry = dict(surfaces(root, report))
    pairs = checked_pairs(geometry, names, disabled, tools)
    reference = load(root/"collision_pairs.json")
    require({frozenset(p) for p in pairs} == {frozenset(r) for r in reference},
            "N02 pair inventory differs")
    return MeshDistances(geometry, pairs)


def clearance(scene, poses, container, row):
    def inspect(pose, incumbent=None):
        cargo = np.eye(4)
        cargo[:3, :3] = Rotation.from_quat(pose[3:7]).as_matrix()
        cargo[:3, 3] = pose[:3]
        return scene.closest({**poses, "carryon": container @ cargo},
                             cargo_incumbent=incumbent)

    best = inspect(row["pose"])
    if "bodies" in row:
        generation = row["arrival"]["generation"]
        active = (generation - 1) // 2
        bodies = row["bodies"]
        require(generation == 2 * active + 1 and 0 <= active < len(bodies)
                and bodies[active][:7] == row["pose"], "invalid active cargo row")
        for index in range(active):
            hit = inspect(bodies[index], best)
            if hit["gap_m"] < best["gap_m"]:
                best = dict(hit, body=index)
    return dict(seq=row["seq"], sim_ns=row["sim_ns"], **best)


def check_path(root, report, rows, out, tools):
    container = np.asarray(report["frames"]["container_link"])
    with np.load(out/"world.npz") as frames:
        names = frames["names"].tolist()
        require(np.array_equal(frames["stamps"], [r["sim_ns"] for r in rows]), "stale transforms")
        scene = movement_scene(root, report, names, tools)
        best = None
        with (out/"clearance.jsonl").open("x", buffering=1) as stream:
            for row, frame in zip(rows, frames["transforms"], strict=True):
                poses = dict(zip(names,frame,strict=True))
                hit = clearance(scene, poses, container, row)
                if "base_fk" in row:
                    require(row["clearance"] == hit, f"live clearance mismatch {row['seq']}")
                print(json.dumps(hit, allow_nan=False),file=stream)
                require(hit["gap_m"] > 0, f"motion collision {hit}")
                if best is None or hit["gap_m"] < best["gap_m"]:
                    best = hit
    return dict(closest=best, checked_pairs=scene.pairs)
