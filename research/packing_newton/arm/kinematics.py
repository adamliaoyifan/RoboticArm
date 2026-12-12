"""Replay the production S20 kinematic tree with Newton, in elfin_base_link."""

import xml.etree.ElementTree as ET

import numpy as np

from packing_newton.physics.actions import rotation


class S20:
    joint_names = tuple(f"elfin_joint{i}" for i in range(1, 7))

    def __init__(self, urdf_xml: str):
        import newton
        import warp as wp

        root = ET.fromstring(urdf_xml)
        # Physics meshes stay on the exporting host. The replay file carries
        # link-local bounds, including offsets from all visual and tool frames.
        tree = ET.Element("robot", name="S20")
        for link in root.findall("link"):
            if link.get("name") != "world":
                ET.SubElement(tree, "link", name=link.attrib["name"])
        limits = {}
        for joint in root.findall("joint"):
            if joint.get("name") == "world_base":
                continue
            if joint.get("type") != "fixed":
                if joint.get("type") != "revolute":
                    raise ValueError("unsupported S20 joint type")
                bound = joint.find("limit").attrib
                limits[joint.attrib["name"]] = [float(bound[k]) for k in ("lower", "upper", "velocity")]
            tree.append(joint)
        if set(limits) != set(self.joint_names):
            raise ValueError("incomplete S20 chain")
        self.limits = np.array([limits[k] for k in self.joint_names])
        if not np.isfinite(self.limits).all() or (self.limits[:, 0] >= self.limits[:, 1]).any():
            raise ValueError("invalid joint limits")
        wp.config.log_level = wp.LOG_WARNING
        builder = newton.ModelBuilder()
        builder.add_urdf(ET.tostring(tree, encoding="unicode"), floating=False,
                         collapse_fixed_joints=False)
        order = [s.rsplit("/", 1)[-1] for s in builder.joint_label]
        if tuple(k for k in order if k in limits) != self.joint_names:
            raise ValueError("unexpected S20 joint order")
        self.links = [s.rsplit("/", 1)[-1] for s in builder.body_label]
        if not {"elfin_base_link", "suction_contact_frame"} <= set(self.links):
            raise ValueError("missing base or contact frame")
        self.model = builder.finalize(device="cpu")
        self.state = self.model.state()

    def fk(self, joints_rad):
        import newton

        q = np.asarray(joints_rad, dtype=float)
        if q.shape != (6,) or not np.isfinite(q).all():
            raise ValueError("invalid joints")
        self.model.joint_q.assign(q.astype(np.float32))
        newton.eval_fk(self.model, self.model.joint_q, self.model.joint_qd, self.state)
        bodies = self.state.body_q.numpy()
        transforms = np.tile(np.eye(4), (len(bodies), 1, 1))
        transforms[:, :3, :3] = rotation(bodies[:, 3:])
        transforms[:, :3, 3] = bodies[:, :3]
        if not np.isfinite(transforms).all():
            raise ValueError("Newton FK produced nonfinite pose")
        return dict(zip(self.links, transforms))


def pose_error(actual, target):
    target = np.asarray(target)
    distance = np.linalg.norm(actual[:3, 3] - target[:3, 3])
    angle = np.arccos(np.clip((np.trace(actual[:3, :3].T @ target[:3, :3]) - 1) / 2, -1, 1))
    return float(distance), float(np.degrees(angle))
