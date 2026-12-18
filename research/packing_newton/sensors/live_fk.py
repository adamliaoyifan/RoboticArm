"""Endpoint kinematics for precision motion scans. No changes to the servo."""
import numpy as np
from scipy.spatial.transform import Rotation

from .live_mesh import rpy_matrix


class EndpointFK:
    """Rebuild base-relative link poses from measured q in the pinned S20 tree."""

    def __init__(self, xml):
        self.chain = []
        axes = []
        known = {"elfin_base_link"}
        for joint in xml.findall("joint"):
            parent = joint.find("parent").get("link")
            child = joint.find("child").get("link")
            if parent not in known:
                continue
            known.add(child)
            origin = joint.find("origin")
            fields = {} if origin is None else origin.attrib
            fixed = rpy_matrix(*(np.fromstring(fields.get(k, "0 0 0"), sep=" ")
                                 for k in ("xyz", "rpy")))
            index = None
            if joint.get("type") != "fixed":
                index = len(axes)
                if (joint.get("type") != "revolute" or
                        joint.get("name") != f"elfin_joint{index+1}"):
                    raise ValueError("unexpected kinematic order")
                axis = np.fromstring(joint.find("axis").get("xyz"), sep=" ")
                axes.append(axis / np.linalg.norm(axis))
            self.chain.append((parent, child, fixed, index))
        if len(axes) != 6 or "livox_frame" not in known:
            raise ValueError("incomplete sensor chain")
        self.axes = np.array(axes)

    def __call__(self, state):
        q = np.asarray(state["q"], dtype=float)
        if q.shape != (6,) or not np.isfinite(q).all():
            raise ValueError("invalid optical feedback")
        turns = Rotation.from_rotvec(self.axes*q[:, None]).as_matrix()
        frames = {"elfin_base_link": np.eye(4)}
        for parent, child, fixed, index in self.chain:
            pose = frames[parent] @ fixed
            if index is not None:
                pose[:3, :3] = pose[:3, :3] @ turns[index]
            frames[child] = pose
        return dict(state, base_fk=frames)
