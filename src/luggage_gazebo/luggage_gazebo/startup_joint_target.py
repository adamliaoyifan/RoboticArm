"""Limit-aware winding for one startup camera IK solution.

This changes winding, never the IK branch or execution authority. A nearby
endpoint can still have no guarded route; MoveGroup remains the path gate.
"""
import hashlib
import math
from pathlib import Path

import numpy as np

from luggage_planning.motion.offline_ik import Urdf, JOINTS


def named_positions(state, joint_names):
    """Reject malformed named arrays before zip could hide missing values."""
    if len(state.name) != len(state.position) or len(set(state.name)) != len(state.name):
        raise ValueError('INITIAL_OBSERVATION_JOINT_STATE_INVALID')
    values = dict(zip(state.name, state.position))
    if any(name not in values or not math.isfinite(values[name]) for name in joint_names):
        raise ValueError('INITIAL_OBSERVATION_IK_JOINTS_MISSING')
    return tuple(float(values[name]) for name in joint_names)


class StartupViewJointModel:
    """Expanded launch model owns limits and FK, bound to its launch receipt."""

    def __init__(self, robot_xml, semantic_xml, expected_sha256):
        self.model_sha256 = hashlib.sha256((robot_xml + semantic_xml).encode()).hexdigest()
        if self.model_sha256 != expected_sha256:
            raise ValueError('INITIAL_OBSERVATION_MODEL_IDENTITY_MISMATCH')
        self.robot = Urdf(robot_xml)
        self.camera_path = self.robot.path_to('camera_depth_optical_frame')

    @classmethod
    def load(cls, run_dir, expected_sha256):
        folder = Path(run_dir)
        return cls((folder / 'robot.urdf').read_text(),
                   (folder / 'robot.srdf').read_text(), expected_sha256)

    def select(self, joint_names, seed_state, solution_state):
        if list(joint_names) != JOINTS:
            raise ValueError('INITIAL_OBSERVATION_CANONICAL_JOINTS_REQUIRED')
        seed = named_positions(seed_state, joint_names)
        original = named_positions(solution_state, joint_names)
        selected, turns = [], []
        for name, start, target in zip(joint_names, seed, original):
            joint = self.robot.joints[name]
            limit = self.robot.root.find(f"joint[@name='{name}']/limit")
            if (joint['type'] != 'revolute' or limit is None
                    or limit.get('lower') is None or limit.get('upper') is None):
                raise ValueError('INITIAL_OBSERVATION_BOUNDED_REVOLUTE_REQUIRED:' + name)
            lower, upper = joint['lower'], joint['upper']
            if (not all(math.isfinite(value) for value in (lower, upper)) or lower >= upper
                    or not lower <= start <= upper or not lower <= target <= upper):
                raise ValueError('INITIAL_OBSERVATION_JOINT_BOUNDS:' + name)
            first = math.ceil((lower - target) / math.tau)
            last = math.floor((upper - target) / math.tau)
            nearest = max(first, min(last, round((start - target) / math.tau)))
            # Constant work even for wide limits. Keep the original on an
            # exact tie; never globally wrap bounded joints to [-pi, pi].
            legal = [(target + math.tau * turn, turn) for turn in {0, nearest}
                     if lower <= target + math.tau * turn <= upper]
            value, turn = min(legal, key=lambda item: (abs(item[0] - start), abs(item[1])))
            selected.append(value)
            turns.append(turn)

        before = self.robot.tcp(original, self.camera_path)
        after = self.robot.tcp(selected, self.camera_path)
        position_error = float(np.linalg.norm(before[:3, 3] - after[:3, 3]))
        rotation_error = float(np.linalg.norm(before[:3, :3] - after[:3, :3]))
        # Numerical equivalence checks, not collision margins. Full route
        # admission still uses MoveGroup with the unknown-interior guard.
        if position_error > 1e-9 or rotation_error > 1e-9:
            raise ValueError('INITIAL_OBSERVATION_WINDING_FK_MISMATCH')
        detail = dict(model_sha256=self.model_sha256, joint_names=list(joint_names),
                      seed=list(seed), original=list(original), selected=selected,
                      winding_turns=turns,
                      original_delta_rad=[q - s for q, s in zip(original, seed)],
                      selected_delta_rad=[q - s for q, s in zip(selected, seed)],
                      fk_position_residual_m=position_error,
                      fk_rotation_matrix_residual=rotation_error,
                      path_admitted=False)
        return selected, detail
