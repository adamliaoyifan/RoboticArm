"""Supplement MoveIt and native certification with the execution ULD triangles."""
import json
import time

import numpy as np
from scipy.spatial.transform import Rotation

from luggage_planning.joint_operation.tool_arm_acm_policy import TOOL_COLLISION_LINKS
from luggage_planning.motion.moveit_state_validity import sample_states
from luggage_planning.motion.offline_ik import JOINTS, Urdf
from luggage_planning.planning_contract.graph import TimedTrajectory
from research.newton_scene.motion_clearance import MeshDistances, surfaces
from research.newton_scene.motion_replay import model_inputs
from .assets import require_release


def samples(trajectory):
    points = trajectory.points
    if list(trajectory.joint_names) != JOINTS or len(points) < 2:
        raise ValueError('INVALID_ULD_TRAJECTORY')
    path = TimedTrajectory(tuple(JOINTS), tuple(p.positions for p in points),
                           tuple(p.velocities for p in points), tuple(p.accelerations for p in points),
                           tuple(p.time_from_start.sec * 10**9 + p.time_from_start.nanosec for p in points))
    if path.time_from_start_ns[0] != 0:
        raise ValueError('MISSING_ULD_START')
    return sample_states(path)


class UldGuard:
    def __init__(self, assets, xyz, rpy):
        require_release(assets)
        root, report = model_inputs(assets)
        frame = np.eye(4)
        frame[:3, 3] = xyz
        frame[:3, :3] = Rotation.from_euler('xyz', rpy).as_matrix()
        if not np.allclose(frame, report['frames']['container_link'], atol=1e-7, rtol=0):
            raise ValueError('ULD_FRAME_MISMATCH')
        self.arm = Urdf((root / 'fk/scene.urdf').read_text())
        links = (*TOOL_COLLISION_LINKS, *(f'elfin_link{i}' for i in range(1, 7)))
        geometry = dict(surfaces(root, report))
        self.paths = {name: self.arm.path_to(name) for name in links}
        if not all(self.paths.values()):
            raise ValueError('MISSING_ULD_LINK')
        self.mesh = MeshDistances({k: geometry[k] for k in ('uld', *links)},
                                  [('uld', link) for link in links])

    def check(self, trajectory, name, record):
        start = time.monotonic()
        closest = None
        for i, q in enumerate(samples(trajectory)):
            hit = self.mesh.closest({link: self.arm.tcp(q, path) for link, path in self.paths.items()},
                                    path_minimum=closest)
            if closest is None or hit['gap_m'] < closest['gap_m']:
                closest = dict(hit, sample=i, q=q)
            if hit['gap_m'] <= 0:
                break
        passed = closest['gap_m'] > 0
        record('uld_path.json', json.dumps(dict(name=name, passed=passed, closest=closest,
               samples=i + 1, elapsed_s=time.monotonic()-start), allow_nan=False).encode())
        return passed
