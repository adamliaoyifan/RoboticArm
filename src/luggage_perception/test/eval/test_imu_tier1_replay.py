"""Replay the Tier 1 25 ms slice gate on teleop_jerk5 and teleop_jerk8.

Skips when the bags are absent. The rule matches ImuTier1::decide: mean
gyro over the slice, minus the rigid FK body rate, drop above 5 deg/s.
"""
import math
import os
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from luggage_perception.eval.bag_mcap_source import iter_bag_messages

try:
    from luggage_planning.motion.offline_ik import JOINTS, load_urdf
except ImportError:  # pragma: no cover - package path is supplied by the workspace
    JOINTS = None
    load_urdf = None

BAGS = {
    "teleop_jerk5": (
        "/home/adamliao/work/robotarm_bags/teleop_jerk/teleop_jerk5",
        [(0.0, 14.0), (105.0, 205.0)],
        0.069,
    ),
    "teleop_jerk8": (
        "/home/adamliao/work/robotarm_bags/teleop_jerk/teleop_jerk8",
        [(0.0, 70.0), (112.0, 126.0)],
        0.078,
    ),
}
GATE_DEG_S = 5.0
SLICE_S = 0.025


def _static(t, windows):
    mask = np.zeros(t.shape, dtype=bool)
    for start, end in windows:
        mask |= (t >= start) & (t < end)
    return mask


def _load(path):
    imu_t, gyro, accel = [], [], []
    joint_t, joint_q = [], []
    base_R = np.eye(3)
    for rec in iter_bag_messages(path, topics=["/livox/imu", "/joint_states", "/tf_static"]):
        if rec.topic == "/tf_static":
            for tr in rec.message.transforms:
                if tr.header.frame_id == "world" and tr.child_frame_id == "elfin_base_link":
                    q = tr.transform.rotation
                    base_R = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
            continue
        if rec.message is None:
            continue
        if rec.topic == "/livox/imu":
            msg = rec.message
            imu_t.append(rec.header_stamp_ns * 1e-9)
            gyro.append([msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z])
            accel.append([
                msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z])
        else:
            msg = rec.message
            index = {name: i for i, name in enumerate(msg.name)}
            if any(name not in index for name in JOINTS):
                continue
            joint_t.append(rec.header_stamp_ns * 1e-9)
            joint_q.append([msg.position[index[name]] for name in JOINTS])
    imu_t = np.asarray(imu_t)
    joint_t = np.asarray(joint_t)
    t0 = min(imu_t[0], joint_t[0])
    return (imu_t - t0, np.asarray(gyro), np.asarray(accel),
            joint_t - t0, np.asarray(joint_q), base_R)


def _fk_omega(urdf, path, times, joints):
    rotations = np.empty((len(times), 3, 3))
    for i, angles in enumerate(joints):
        rotations[i] = urdf.tcp(angles, path)[:3, :3]
    omega = np.zeros((len(times), 3))
    if len(times) >= 3:
        rel = np.einsum("nji,njk->nik", rotations[:-2], rotations[2:])
        dt = (times[2:] - times[:-2])[:, None]
        omega[1:-1] = Rotation.from_matrix(rel).as_rotvec() / dt
        omega[0] = omega[1]
        omega[-1] = omega[-2]
    return rotations, omega


def _slice_drop_fraction(imu_t, gyro, bias, joint_t, omega, static):
    motion = ~static
    if not motion.any():
        return 0.0
    t_end = float(imu_t[motion].max())
    begin = float(imu_t[motion].min())
    dropped = total = 0
    while begin < t_end:
        end = begin + SLICE_S
        sel = (imu_t >= begin) & (imu_t <= end) & motion
        if int(sel.sum()) >= 2:
            total += 1
            # Rigid rate at the slice: interpolate the body rate already in the IMU frame.
            w = np.column_stack([
                np.interp(imu_t[sel], joint_t, omega[:, axis]) for axis in range(3)])
            sample = np.linalg.norm(gyro[sel] - bias - w, axis=1) * 180.0 / math.pi
            if float(sample.max()) > GATE_DEG_S:
                dropped += 1
        begin = end
    return dropped / float(total) if total else 0.0


class TestImuTier1Replay(unittest.TestCase):
    def test_bags_match_the_measured_gate(self):
        if load_urdf is None or any(not os.path.isdir(path) for path, _, _ in BAGS.values()):
            self.skipTest("teleop bags or FK are not on this machine")
        urdf = load_urdf(scene_tf_config=None)
        chain = urdf.path_to("livox_imu_frame")
        for name, (path, windows, expected) in BAGS.items():
            imu_t, gyro, accel, joint_t, joint_q, base_R = _load(path)
            rotations, omega = _fk_omega(urdf, chain, joint_t, joint_q)
            static = _static(imu_t, windows)
            bias = gyro[static].mean(axis=0)
            self.assertAlmostEqual(bias[2] * 180.0 / math.pi, -1.13, delta=0.05, msg=name)
            direction = accel[static] / np.linalg.norm(accel[static], axis=1)[:, None]
            measured = direction.mean(axis=0)
            measured /= np.linalg.norm(measured)
            js = _static(joint_t, windows)
            r_base = rotations[js].mean(axis=0)
            u, _, vt = np.linalg.svd(r_base)
            if np.linalg.det(u @ vt) < 0:
                u[:, -1] *= -1
            expected_up = (base_R @ (u @ vt)).T @ np.array([0.0, 0.0, 1.0])
            tilt = math.degrees(math.acos(float(np.clip(measured @ expected_up, -1.0, 1.0))))
            # Route E (2026-12-10) moved the measured 4.19 deg seat into mid360_origin.xacro,
            # bringing static gravity tilt inside Tier 1's 1.0 deg healthy gate (was 4.06 deg).
            self.assertLess(tilt, 1.0, msg=f"{name}: static gravity tilt {tilt:.3f} deg")
            fraction = _slice_drop_fraction(imu_t, gyro, bias, joint_t, omega, static)
            self.assertAlmostEqual(fraction, expected, delta=0.03, msg=name)


if __name__ == "__main__":
    unittest.main()
