"""实机代码 (site / real-cell). Not part of the Gazebo simulation stack.

Offline tests for the read-only CPS monitor path: fake CPS SDK, real ROS
messages. No device network. Verifies

- monitor_only connect / tick / disconnect never write the controller
- the telemetry tick publishes every field the S20 SDK already gives,
  including jerk, current, and per-field sources (schema v6)
- HRIF_ReadCmdJointVel / HRIF_ReadCmdJointCur: missing method or non-zero
  return marks the field unavailable, never held over from the last frame
- the Humble JointTrajectoryControllerState (no speed_scaling_factor) is
  filled without raising
"""

from __future__ import annotations

import json
import time
import unittest

import elfin_trajectory_executor.cps_telemetry_node as cps_telemetry_node
from elfin_trajectory_executor.huayan_interface import ConnectionState, HuayanInterface


class _Log:
    def __init__(self):
        self.lines = []

    def info(self, msg):
        self.lines.append(("info", str(msg)))

    def warn(self, msg):
        self.lines.append(("warn", str(msg)))

    warning = warn

    def error(self, msg):
        self.lines.append(("error", str(msg)))


class FakeNode:
    def __init__(self):
        self._log = _Log()

    def get_logger(self):
        return self._log


class FakeMonitorCPS:
    """Monitor-only CPS SDK double. Every write method lands in write_calls."""

    def __init__(self):
        self.calls = []
        self.write_calls = []
        self.positions = [0.0] * 6
        self.velocities = [0.0] * 6
        self.currents = [1.5] * 6
        self.cmd_positions = [0.0] * 6
        self.cmd_velocities = [0.4] * 6
        self.cmd_currents = [0.7] * 6
        self.cmd_vel_ret = 0
        self.cmd_cur_ret = 0
        self.act_cur_ret = 0
        self.joint_max_vel = [120.0] * 6
        self.joint_max_acc = [80.0] * 6
        self.joint_max_jerk = [200.0] * 6

    def _read(self, name):
        self.calls.append(name)

    def _write(self, name):
        self.calls.append(name)
        self.write_calls.append(name)
        return 0

    def HRIF_Connect(self, *a):
        self._read("HRIF_Connect")
        return 0

    def HRIF_DisConnect(self, *a):
        self._read("HRIF_DisConnect")
        return 0

    def HRIF_Connect2Box(self, *a):
        self._read("HRIF_Connect2Box")
        return 0

    def HRIF_ReadVersion(self, box, rbt, result):
        self._read("HRIF_ReadVersion")
        result.clear()
        result.extend(["V1", "CPS", "Codesys", "S20"])
        return 0

    def HRIF_ReadJointMaxVel(self, box, rbt, result):
        self._read("HRIF_ReadJointMaxVel")
        result.clear()
        result.extend(str(v) for v in self.joint_max_vel)
        return 0

    def HRIF_ReadJointMaxAcc(self, box, rbt, result):
        self._read("HRIF_ReadJointMaxAcc")
        result.clear()
        result.extend(str(v) for v in self.joint_max_acc)
        return 0

    def HRIF_ReadJointMaxJerk(self, box, rbt, result):
        self._read("HRIF_ReadJointMaxJerk")
        result.clear()
        result.extend(str(v) for v in self.joint_max_jerk)
        return 0

    def HRIF_ReadActPos(self, box, rbt, result):
        self._read("HRIF_ReadActPos")
        result.clear()
        result.extend(self.positions)
        result.extend([0.0, 0.0, 400.0, 180.0, 0.0, 180.0])
        return 0

    def HRIF_ReadActJointVel(self, box, rbt, result):
        self._read("HRIF_ReadActJointVel")
        result.clear()
        result.extend(str(v) for v in self.velocities)
        return 0

    def HRIF_ReadActJointCur(self, box, rbt, result):
        self._read("HRIF_ReadActJointCur")
        result.clear()
        result.extend(str(v) for v in self.currents)
        return self.act_cur_ret

    def HRIF_ReadCmdJointPos(self, box, rbt, result):
        self._read("HRIF_ReadCmdJointPos")
        result.clear()
        result.extend(str(v) for v in self.cmd_positions)
        return 0

    def HRIF_ReadCmdJointVel(self, box, rbt, result):
        self._read("HRIF_ReadCmdJointVel")
        result.clear()
        result.extend(str(v) for v in self.cmd_velocities)
        return self.cmd_vel_ret

    def HRIF_ReadCmdJointCur(self, box, rbt, result):
        self._read("HRIF_ReadCmdJointCur")
        result.clear()
        result.extend(str(v) for v in self.cmd_currents)
        return self.cmd_cur_ret

    def HRIF_ReadBoxDI(self, box, bit, result):
        self._read("HRIF_ReadBoxDI")
        result.clear()
        result.append("0")
        return 0

    def HRIF_ReadBoxDO(self, box, bit, result):
        self._read("HRIF_ReadBoxDO")
        result.clear()
        result.append("0")
        return 0

    def HRIF_ReadRobotState(self, box, rbt, result):
        self._read("HRIF_ReadRobotState")
        result.clear()
        result.extend(["0", "1"])
        return 0

    def HRIF_ReadCurFSM(self, box, rbt, result):
        self._read("HRIF_ReadCurFSM")
        result.clear()
        result.extend([33, "StandBy"])
        return 0

    def HRIF_GetErrorCodeStr(self, box, code, result):
        self._read("HRIF_GetErrorCodeStr")
        result.clear()
        result.append("err-%s" % code)
        return 0

    def HRIF_Electrify(self, *a):
        return self._write("HRIF_Electrify")

    def HRIF_Connect2Controller(self, *a):
        return self._write("HRIF_Connect2Controller")

    def HRIF_GrpEnable(self, *a):
        return self._write("HRIF_GrpEnable")

    def HRIF_GrpDisable(self, *a):
        return self._write("HRIF_GrpDisable")

    def HRIF_GrpReset(self, *a):
        return self._write("HRIF_GrpReset")

    def HRIF_GrpStop(self, *a):
        return self._write("HRIF_GrpStop")

    def HRIF_BlackOut(self, *a):
        return self._write("HRIF_BlackOut")

    def HRIF_SetJointMaxVel(self, *a):
        return self._write("HRIF_SetJointMaxVel")

    def HRIF_SetJointMaxAcc(self, *a):
        return self._write("HRIF_SetJointMaxAcc")

    def HRIF_SetJointMaxJerk(self, *a):
        return self._write("HRIF_SetJointMaxJerk")

    def HRIF_SetBoxDO(self, *a):
        return self._write("HRIF_SetBoxDO")

    def HRIF_SetEndDO(self, *a):
        return self._write("HRIF_SetEndDO")


class NoCmdTelemetryCPS(FakeMonitorCPS):
    """Simulates an SDK build without the command telemetry methods."""

    HRIF_ReadCmdJointVel = None
    HRIF_ReadCmdJointCur = None


def make_iface(cps=None, monitor_only=True):
    node = FakeNode()
    iface = HuayanInterface(node, poll_interval_s=0.0)
    iface._cps = cps if cps is not None else FakeMonitorCPS()
    iface._monitor_only = monitor_only
    iface._set_state(ConnectionState.READY)
    iface._read_controller_motion_limits()
    return iface


def step_refresh(iface, dt_s=0.02):
    """One refresh with a forced, deterministic derivative dt."""
    iface._last_refresh_mono = time.monotonic() - dt_s
    iface._refresh_positions()


class MonitorOnlyWritesNothing(unittest.TestCase):
    def test_connect_tick_disconnect_never_write(self):
        iface = make_iface(cps=FakeMonitorCPS())
        iface._set_state(ConnectionState.DISCONNECTED)
        self.assertTrue(iface.connect(monitor_only=True))
        step_refresh(iface)
        ok, reason = iface.set_do_bit(0, 1)
        self.assertFalse(ok)
        self.assertIn("monitor_only", reason)
        iface.disconnect()
        cps = iface._cps
        self.assertEqual(cps.write_calls, [])
        self.assertIn("HRIF_DisConnect", cps.calls)
        self.assertNotIn("HRIF_Electrify", cps.calls)
        self.assertNotIn("HRIF_GrpEnable", cps.calls)
        self.assertNotIn("HRIF_GrpDisable", cps.calls)
        self.assertNotIn("HRIF_BlackOut", cps.calls)


class CmdTelemetryReads(unittest.TestCase):
    def test_monitor_refresh_reads_cmd_vel_and_cur(self):
        iface = make_iface()
        step_refresh(iface)
        self.assertEqual(iface.cmd_velocities_deg, [0.4] * 6)
        self.assertEqual(iface.cmd_currents_a, [0.7] * 6)
        self.assertTrue(iface.last_cmd_vel_ok)
        self.assertTrue(iface.last_cmd_cur_ok)
        self.assertEqual(iface.cmd_vel_source, "cps")
        self.assertEqual(iface.cmd_cur_source, "cps")

    def test_nonfinite_command_readings_are_unavailable(self):
        iface = make_iface()
        step_refresh(iface)
        iface._cps.cmd_velocities[2] = float("nan")
        iface._cps.cmd_currents[1] = float("inf")
        step_refresh(iface)
        self.assertIsNone(iface.cmd_velocities_deg)
        self.assertIsNone(iface.cmd_currents_a)
        self.assertFalse(iface.last_cmd_vel_ok)
        self.assertFalse(iface.last_cmd_cur_ok)

    def test_nonzero_return_never_holds_last_frame(self):
        iface = make_iface()
        step_refresh(iface)
        iface._cps.cmd_vel_ret = 1
        iface._cps.cmd_cur_ret = 20017
        step_refresh(iface)
        self.assertIsNone(iface.cmd_velocities_deg)
        self.assertIsNone(iface.cmd_currents_a)
        self.assertFalse(iface.last_cmd_vel_ok)
        self.assertFalse(iface.last_cmd_cur_ok)
        self.assertEqual(iface.cmd_vel_source, "none")
        self.assertEqual(iface.cmd_cur_source, "none")

    def test_sdk_missing_marks_unavailable_and_warns_once(self):
        cps = NoCmdTelemetryCPS()
        iface = make_iface(cps=cps)
        step_refresh(iface)
        step_refresh(iface)
        self.assertEqual(iface.cmd_vel_source, "sdk_missing")
        self.assertEqual(iface.cmd_cur_source, "sdk_missing")
        self.assertFalse(iface.last_cmd_vel_ok)
        self.assertFalse(iface.last_cmd_cur_ok)
        warns = [m for _, m in iface._node.get_logger().lines if "not in this CPS SDK" in m]
        self.assertEqual(len(warns), 2)

    def test_execute_refresh_skips_cmd_reads(self):
        iface = make_iface(monitor_only=False)
        step_refresh(iface)
        self.assertNotIn("HRIF_ReadCmdJointVel", iface._cps.calls)
        self.assertNotIn("HRIF_ReadCmdJointCur", iface._cps.calls)
        self.assertFalse(iface.last_cmd_vel_ok)
        self.assertFalse(iface.last_cmd_cur_ok)


class S20TelemetryCoverage(unittest.TestCase):
    def _iface_with_motion(self):
        iface = make_iface()
        iface._cps.velocities = [0.0] * 6
        step_refresh(iface)
        iface._cps.velocities = [1.0] * 6
        step_refresh(iface)
        return iface

    def test_limits_current_jerk_covered(self):
        iface = self._iface_with_motion()
        self.assertEqual(iface.vel_source, "cps")
        self.assertEqual(iface.acc_source, "finite_diff")
        self.assertEqual(iface.jerk_source, "finite_diff")
        # 0 -> 1 deg/s over the forced dt (>=0.02 s): acc <= 50 < 80 limit,
        # jerk = acc/dt > 200 limit, so the over_limit flags split by field.
        dt = iface.last_derivative_dt_s
        acc = iface.current_accelerations_deg[0]
        jerk = iface.current_jerk_deg[0]
        self.assertAlmostEqual(acc, 1.0 / dt, places=6)
        self.assertAlmostEqual(jerk, acc / dt, places=6)
        self.assertAlmostEqual(
            iface.current_jerk[0],
            jerk * 0.017453292519943295,
            places=6,
        )
        self.assertEqual(iface.current_currents, [1.5] * 6)
        motion = iface.joint_motion_dict()
        self.assertEqual(motion["limits_deg"]["vel_deg_s"], [120.0] * 6)
        self.assertEqual(motion["limits_deg"]["acc_deg_s2"], [80.0] * 6)
        self.assertEqual(motion["limits_deg"]["jerk_deg_s3"], [200.0] * 6)
        self.assertEqual(motion["over_limit"]["vel"], [False] * 6)
        self.assertEqual(motion["over_limit"]["acc"], [False] * 6)
        self.assertEqual(motion["over_limit"]["jerk"], [True] * 6)
        self.assertEqual(motion["sources"]["jerk"], "finite_diff")


class Recorder:
    def __init__(self):
        self.msgs = []

    def publish(self, msg):
        self.msgs.append(msg)


class CpsTelemetryNodeTick(unittest.TestCase):
    def setUp(self):
        import rclpy

        rclpy.init()
        self._rclpy = rclpy
        self._orig_iface = cps_telemetry_node.HuayanInterface
        cps = FakeMonitorCPS()
        cps.velocities = [5.0] * 6
        cps.positions = [0.0] * 6
        self.iface = make_iface(cps=cps)
        cps_telemetry_node.HuayanInterface = lambda **kwargs: self.iface
        self.node = cps_telemetry_node.CpsTelemetryNode()
        for attr in (
            "_js_pub", "_fault_pub", "_motion_pub", "_kin_pub",
            "_tcp_pub", "_json_pub", "_rate_pub", "_vacuum_pub",
        ):
            setattr(self.node, attr, Recorder())
        self.cps = cps

    def tearDown(self):
        cps_telemetry_node.HuayanInterface = self._orig_iface
        if not getattr(self, "_destroyed", False):
            self.node.destroy_node()
        self._rclpy.shutdown()

    def test_tick_publishes_v6_payload_on_humble_messages(self):
        step_refresh(self.iface)
        self.node._tick()
        payload = json.loads(self.node._json_pub.msgs[-1].data)
        self.assertEqual(payload["schema"], "elfin_cps_telemetry/v6")
        self.assertEqual(payload["q_cmd_vel_deg_s"], [0.4] * 6)
        self.assertEqual(payload["i_cmd_a"], [0.7] * 6)
        self.assertEqual(payload["q_cmd_vel_source"], "cps")
        self.assertEqual(payload["i_cmd_source"], "cps")
        self.assertTrue(payload["sample_ok"]["cmd_vel"])
        self.assertTrue(payload["sample_ok"]["cmd_cur"])
        self.assertEqual(len(payload["jerk_deg_s3"]), 6)
        self.assertEqual(len(payload["jerk_rad_s3"]), 6)
        self.assertIn(payload["jerk_source"], ("finite_diff", "none"))
        self.assertIn(payload["qdd_source"], ("finite_diff", "none"))
        self.assertIn(payload["vel_source"], ("cps", "finite_diff", "none"))

        kin = self.node._kin_pub.msgs[-1]
        if hasattr(kin, "speed_scaling_factor"):
            self.assertEqual(kin.speed_scaling_factor, 1.0)
        self.assertEqual(len(kin.feedback.effort), 6)
        self.assertEqual(len(kin.reference.positions), 6)
        js = self.node._js_pub.msgs[-1]
        self.assertEqual(len(js.effort), 6)
        self.assertTrue(self.node._motion_pub.msgs[-1].data.startswith('{"schema"'))

    def test_failed_cur_and_cmd_reads_publish_empty_not_stale(self):
        step_refresh(self.iface)
        self.cps.act_cur_ret = 1
        self.cps.cmd_vel_ret = 1
        self.cps.cmd_cur_ret = 1
        self.cps.velocities = [9.9] * 6
        self.node._tick()
        payload = json.loads(self.node._json_pub.msgs[-1].data)
        self.assertEqual(payload["i_a"], [])
        self.assertEqual(payload["q_cmd_vel_deg_s"], [])
        self.assertEqual(payload["i_cmd_a"], [])
        self.assertFalse(payload["sample_ok"]["cur"])
        self.assertFalse(payload["sample_ok"]["cmd_vel"])
        self.assertFalse(payload["sample_ok"]["cmd_cur"])

    def test_destroy_disconnects_without_writes(self):
        self.node.destroy_node()
        self._destroyed = True
        self.assertEqual(self.cps.write_calls, [])
        self.assertIn("HRIF_DisConnect", self.cps.calls)


if __name__ == "__main__":
    unittest.main()
