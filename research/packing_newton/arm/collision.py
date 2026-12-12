"""Conservative oriented collision bounds. Production retains continuous certification."""

import numpy as np


def gap(left, right):
    """Maximum separating-axis projection in metres, positive only if disjoint."""
    transform, size = left
    other, other_size = right
    a, b = transform[:3, :3].T, other[:3, :3].T
    axes = np.concatenate((a, b, np.cross(a[:, None, :], b).reshape(-1, 3)))
    lengths = np.linalg.norm(axes, axis=1)
    axes = axes[lengths > 1e-8] / lengths[lengths > 1e-8, None]
    radii = np.abs(axes @ a.T) @ size / 2 + np.abs(axes @ b.T) @ other_size / 2
    return float(np.max(np.abs(axes @ (other[:3, 3] - transform[:3, 3])) - radii))


def box(transform, size):
    tf, dims = np.asarray(transform, dtype=float), np.asarray(size, dtype=float)
    if (tf.shape != (4, 4) or dims.shape != (3,) or not np.isfinite(tf).all()
            or not np.isfinite(dims).all() or np.any(dims <= 0)
            or not np.allclose(tf[:3, :3].T @ tf[:3, :3], np.eye(3), atol=1e-6)
            or not np.allclose(tf[3], [0, 0, 0, 1]) or np.linalg.det(tf[:3, :3]) < 0):
        raise ValueError("invalid collision bound")
    return tf, dims


class CollisionScene:
    def __init__(self, case):
        self.obstacles = [(item["name"], box(item["base_from_box"], item["size"]))
                          for item in case["obstacles"]]
        self.links = [(item["link"], box(item["link_from_box"], item["size"]))
                      for item in case["link_bounds"]]
        if not self.links or not self.obstacles:
            raise ValueError("missing collision bounds")
        self.centres = np.stack([tf[:3, 3] for _, (tf, _) in self.obstacles])
        self.radii = np.array([np.linalg.norm(np.abs(tf[:3, :3]) @ size / 2)
                               for _, (tf, size) in self.obstacles])
        self.allowed = {tuple(pair) for pair in case["allowed_contacts"]}
        self.payload = box(case["tool_from_payload"], case["payload_size"])
        self.static_payload = {
            "pick": box(case["base_from_pick_box"], case["payload_size"]),
            "retreat": box(case["base_from_settled_box"], case["payload_size"]),
        }
        self.minimum_gap = None

    def _candidates(self, bound, phase):
        """A face-axis lower bound can exclude only pairs above the running minimum."""
        if self.minimum_gap is None:
            yield from self.obstacles
        else:
            transform, size = bound
            axes = transform[:3, :3].T
            axes = axes / np.linalg.norm(axes, axis=1)[:, None]
            extents = np.abs(axes @ transform[:3, :3]) @ size / 2
            distances = np.abs((self.centres - transform[:3, 3]) @ axes.T)
            lower = np.max(distances - extents, axis=1) - self.radii
            excluded = lower > max(0., self.minimum_gap) + 1e-9
            for index in np.flatnonzero(~excluded):
                yield self.obstacles[index]
        if phase in self.static_payload:
            yield "payload", self.static_payload[phase]

    def inspect(self, poses, phase):
        moving = [(name, (poses[name] @ offset, size)) for name, (offset, size) in self.links]
        if phase == "carry":
            offset, size = self.payload
            moving.append(("payload", (poses["suction_contact_frame"] @ offset, size)))
        for link, bound in moving:
            for name, obstacle in self._candidates(bound, phase):
                if (phase, link, name) in self.allowed:
                    continue
                separation = gap(bound, obstacle)
                if self.minimum_gap is None or separation < self.minimum_gap:
                    self.minimum_gap = separation
                if separation <= 0:
                    return dict(link=link, obstacle=name, projected_gap_m=separation)
        return None
