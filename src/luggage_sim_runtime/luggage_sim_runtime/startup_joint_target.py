"""Model-bound seed refinement and winding for one native camera IK call.

Refinement proposes a physical branch near the measured state; final winding
changes only its coordinate representation. Neither grants execution authority.
Native collision-aware IK and the guarded MoveGroup route remain mandatory.
"""
import hashlib
import math
from pathlib import Path

import numpy as np

from luggage_planning.motion.offline_ik import Urdf, JOINTS, refine_to_pose


# Numerical convergence checks for an IK hint, not physical safety margins.
SEED_POSITION_TOLERANCE_M = 1e-6
SEED_ROTATION_TOLERANCE_RAD = 1e-6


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

    def _bounded_limits(self, joint_names, *states):
        if list(joint_names) != JOINTS:
            raise ValueError('INITIAL_OBSERVATION_CANONICAL_JOINTS_REQUIRED')
        limits = []
        for index, name in enumerate(joint_names):
            joint = self.robot.joints[name]
            limit = self.robot.root.find(f"joint[@name='{name}']/limit")
            if (joint['type'] != 'revolute' or limit is None
                    or limit.get('lower') is None or limit.get('upper') is None):
                raise ValueError('INITIAL_OBSERVATION_BOUNDED_REVOLUTE_REQUIRED:' + name)
            lower, upper = joint['lower'], joint['upper']
            if (not all(math.isfinite(value) for value in (lower, upper)) or lower >= upper
                    or any(not lower <= state[index] <= upper for state in states)):
                raise ValueError('INITIAL_OBSERVATION_JOINT_BOUNDS:' + name)
            limits.append((lower, upper))
        return limits

    def refine_seed(self, joint_names, measured_state, position_world, quaternion_xyzw):
        """One bounded deterministic refinement, used only as a native IK hint.

        A distant native IK branch can put the robot in its own camera view.
        Starting from the actual state retains a nearby physical branch when
        this solver converges. This does not promise visibility or a safe route.
        Ordinary nonconvergence retains the original seed; a corrupted claimed
        solution refuses instead of silently becoming a motion target.
        """
        from scipy.spatial.transform import Rotation

        measured = named_positions(measured_state, joint_names)
        limits = self._bounded_limits(joint_names, measured)
        position = np.asarray(position_world, dtype=float)
        quaternion = np.asarray(quaternion_xyzw, dtype=float)
        if (self.robot.root_link != 'world' or position.shape != (3,)
                or quaternion.shape != (4,) or not np.all(np.isfinite(position))
                or not np.all(np.isfinite(quaternion)) or np.linalg.norm(quaternion) == 0):
            raise ValueError('INITIAL_OBSERVATION_IK_SEED_TARGET_INVALID')
        refined, solver = refine_to_pose(
            self.robot, self.camera_path, position, quaternion, measured,
            pos_tol=SEED_POSITION_TOLERANCE_M, rot_tol=SEED_ROTATION_TOLERANCE_RAD)
        detail = dict(model_sha256=self.model_sha256, joint_names=list(joint_names),
                      measured_seed=list(measured), target_position_world=position.tolist(),
                      target_quaternion_xyzw=quaternion.tolist(), solver=solver,
                      status='not_converged', refined_seed=None, motion_authority=False)
        if refined is None:
            return None, detail
        values = np.asarray(refined, dtype=float)
        if (values.shape != (6,) or not np.all(np.isfinite(values))
                or any(not lower <= value <= upper for value, (lower, upper) in zip(values, limits))):
            raise ValueError('INITIAL_OBSERVATION_IK_SEED_SOLUTION_INVALID')
        actual = self.robot.tcp(values, self.camera_path)
        position_error = float(np.linalg.norm(actual[:3, 3] - position))
        rotation_error = float((Rotation.from_matrix(actual[:3, :3]).inv()
                                * Rotation.from_quat(quaternion)).magnitude())
        if (not solver.get('ok') or position_error > SEED_POSITION_TOLERANCE_M
                or rotation_error > SEED_ROTATION_TOLERANCE_RAD):
            raise ValueError('INITIAL_OBSERVATION_IK_SEED_FK_MISMATCH')
        detail.update(status='refined', refined_seed=values.tolist(),
                      fk_position_residual_m=position_error, fk_rotation_residual_rad=rotation_error)
        return tuple(float(value) for value in values), detail

    def select(self, joint_names, seed_state, solution_state):
        seed = named_positions(seed_state, joint_names)
        original = named_positions(solution_state, joint_names)
        limits = self._bounded_limits(joint_names, seed, original)
        selected, turns = [], []
        for start, target, (lower, upper) in zip(seed, original, limits):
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
