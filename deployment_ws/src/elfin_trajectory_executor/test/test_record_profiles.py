"""实机代码 (site / real-cell). Not part of the Gazebo simulation stack."""

import json
import unittest
from pathlib import Path

from elfin_trajectory_executor.huayan_interface import HuayanInterface
from elfin_trajectory_executor.record_profiles import (
    CATALOG,
    HISTORY_SECONDS,
    MOTION,
    POST_TRIGGER_SECONDS,
    PRE_TRIGGER_SECONDS,
    RobotFault,
    joint_motion_sample,
    launch_arguments,
    local_joint_source,
    main,
    next_acc_and_jerk,
    parse_robot_fault,
    render_recorder_yaml,
    rising_controller_estop,
    run_menu,
    session_from_ids,
    trigger_payload,
)


def _index(topic_id):
    return [spec.topic_id for spec in CATALOG].index(topic_id) + 1


def _menu(answers):
    lines = iter(answers)
    notes = []
    session = run_menu(lambda: next(lines), notes.append)
    return session, "\n".join(notes)


class RecordMenuTest(unittest.TestCase):
    def test_window_is_ten_before_and_two_after(self):
        self.assertEqual(PRE_TRIGGER_SECONDS, 10.0)
        self.assertEqual(POST_TRIGGER_SECONDS, 2.0)
        self.assertGreaterEqual(HISTORY_SECONDS, PRE_TRIGGER_SECONDS)

    def test_pendant_can_skip_the_local_joint_publisher(self):
        session, notes = _menu(["1", "n", "1", ""])
        self.assertEqual(session.mode, "pendant")
        self.assertFalse(session.publish_joint_states)
        self.assertEqual(local_joint_source(session.mode, False), "none")
        self.assertIn("publish_joint_states:=false", launch_arguments(session))
        self.assertIn("/joint_states", notes)

    def test_real_without_joint_publisher_still_starts_the_executor(self):
        session, _notes = _menu(["2", "n", "1", ""])
        self.assertEqual(
            local_joint_source(session.mode, session.publish_joint_states),
            "executor_without_joint_states",
        )
        self.assertIn("record_mode:=real", launch_arguments(session))
        self.assertIn("publish_joint_states:=false", launch_arguments(session))

    def test_attach_refuses_to_start_the_joint_publisher(self):
        session, notes = _menu(["3", "y", "n", "1", ""])
        self.assertEqual(session.mode, "attach")
        self.assertFalse(session.publish_joint_states)
        self.assertEqual(launch_arguments(session), ())
        self.assertIn("attach 不在本机启动关节发布", notes)

    def test_topic_numbers_toggle_and_livox_types_are_exclusive(self):
        session, _notes = _menu(["1", "y", "1", str(_index("joint_states")), ""])
        self.assertNotIn("joint_states", session.topic_ids)

        custom = str(_index("livox_custom"))
        cloud = str(_index("livox_cloud"))
        session, notes = _menu(["1", "n", "2", cloud, "", custom, ""])
        self.assertIn("livox_cloud", session.topic_ids)
        self.assertNotIn("livox_custom", session.topic_ids)
        self.assertIn("只能留一种", notes)

    def test_yaml_uses_the_selected_livox_type_and_the_estop_window(self):
        site = session_from_ids("pendant", True, ("joint_states", "livox_custom", "tf_static"))
        perception = session_from_ids("attach", False, ("joint_states", "livox_cloud", "tf_static"))
        site_yaml = render_recorder_yaml(site, "/tmp/site")
        perception_yaml = render_recorder_yaml(perception, "/tmp/perception")
        self.assertIn("pre_trigger_seconds: 10.0", site_yaml)
        self.assertIn("post_trigger_seconds: 2.0", site_yaml)
        self.assertIn("history_retention_seconds: 12.0", site_yaml)
        self.assertIn("livox_ros_driver2/msg/CustomMsg", site_yaml)
        self.assertNotIn("PointCloud2", site_yaml)
        self.assertIn("sensor_msgs/msg/PointCloud2", perception_yaml)
        self.assertNotIn("CustomMsg", perception_yaml)
        self.assertIn("context_topics: [/tf_static]", site_yaml)

    def test_unknown_mode_and_bad_fault_payloads_are_rejected(self):
        with self.assertRaises(ValueError):
            session_from_ids("sim", True, ("joint_states",))
        self.assertIsNone(parse_robot_fault("not-json"))
        self.assertIsNone(parse_robot_fault(json.dumps({"schema": "elfin_robot_fault/v1"})))

    def test_estop_rising_edge_fires_once_per_rise(self):
        idle = RobotFault(0, 0, 0, 0, 33, "StandBy", "")
        tripped = RobotFault(1, 1, 12, 3, 5, "EmergencyStop", "加速度超限")
        self.assertFalse(rising_controller_estop(None, idle))
        self.assertTrue(rising_controller_estop(idle, tripped))
        self.assertFalse(rising_controller_estop(tripped, tripped))
        self.assertFalse(rising_controller_estop(tripped, idle))
        self.assertTrue(rising_controller_estop(idle, tripped))
        payload = trigger_payload("selected", "estop_1", tripped)
        profile, request_id, reason = payload.split("|", 2)
        self.assertEqual(profile, "selected")
        self.assertEqual(request_id, "estop_1")
        self.assertIn("code=12", reason)
        self.assertIn("加速度超限", reason)

    def test_flags_match_the_menu(self):
        code = main(["--mode", "real", "--joints", "n", "--topics", "motion"])
        self.assertEqual(code, 0)


class JointMotionTest(unittest.TestCase):
    def test_jerk_waits_for_a_real_previous_acceleration(self):
        acc, jerk, acc_source, jerk_source = next_acc_and_jerk(
            [0.0] * 6, [10.0] + [0.0] * 5, [0.0] * 6, False, 0.1,
        )
        self.assertEqual(acc[0], 100.0)
        self.assertEqual(jerk[0], 0.0)
        self.assertEqual(acc_source, "finite_diff")
        self.assertEqual(jerk_source, "none")
        acc2, jerk2, acc_source2, jerk_source2 = next_acc_and_jerk(
            [10.0] + [0.0] * 5, [30.0] + [0.0] * 5, acc, True, 0.1,
        )
        self.assertEqual(acc2[0], 200.0)
        self.assertEqual(jerk2[0], 1000.0)
        self.assertEqual((acc_source2, jerk_source2), ("finite_diff", "finite_diff"))

    def test_sample_carries_derivatives_limits_and_over_limit(self):
        sample = joint_motion_sample(
            [1, 0, 0, 0, 0, 0],
            [0, 50, 0, 0, 0, 0],
            [0, 0, 400, 0, 0, 0],
            [0, 0, 0, 9000, 0, 0],
            [1, 0, 0, 0, 0, 0],
            "cps",
            "finite_diff",
            "finite_diff",
            0.02,
            [180] * 6,
            [360] * 6,
            [8000] * 6,
            {"emergency_stop": 1, "error_code": 12, "error_axis": 3, "error_text": "acc", "fsm": 5},
        )
        self.assertEqual(sample["schema"], "elfin_joint_motion/v1")
        self.assertEqual(len(sample["qd_deg_s"]), 6)
        self.assertEqual(len(sample["qdd_deg_s2"]), 6)
        self.assertEqual(len(sample["jerk_deg_s3"]), 6)
        self.assertAlmostEqual(sample["qdd_rad_s2"][2], 400.0 * 3.141592653589793 / 180.0)
        self.assertFalse(sample["over_limit"]["vel"][1])
        self.assertTrue(sample["over_limit"]["acc"][2])
        self.assertTrue(sample["over_limit"]["jerk"][3])
        self.assertEqual(sample["emergency_stop"], 1)
        self.assertEqual(sample["error_code"], 12)
        self.assertIn("joint_motion", MOTION)

    def test_missing_derivative_does_not_count_as_over_limit(self):
        sample = joint_motion_sample(
            [0] * 6, [0] * 6, [999] * 6, [0] * 6, [],
            "none", "none", "none", 0.0,
            [1] * 6, [1] * 6, [1] * 6,
        )
        self.assertEqual(sample["over_limit"]["acc"], [False] * 6)


class ReadRobotFaultTest(unittest.TestCase):
    def _iface(self, state):
        class Fake:
            def __init__(self):
                self.state_calls = 0
                self.error_calls = 0

            def HRIF_ReadRobotState(self, _box, _rbt, result):
                self.state_calls += 1
                result.extend(state)
                return 0

            def HRIF_ReadCurFSM(self, _box, _rbt, result):
                result.extend(["5", "EmergencyStop"])
                return 0

            def HRIF_GetErrorCodeStr(self, _box, _code, result):
                self.error_calls += 1
                result.append("joint acceleration")
                return 0

        fake = Fake()
        iface = HuayanInterface.__new__(HuayanInterface)
        iface._cps = fake
        iface._fault_mono = 0.0
        iface._fault_cache = None
        iface._fault_error_code = None
        iface._fault_error_text = ""
        return iface, fake

    def test_index_7_is_the_estop_bit_and_zero_code_skips_the_text_lookup(self):
        state = ["0", "1", "0", "0", "0", "1", "0", "1", "0", "1", "1", "1", "1"]
        iface, fake = self._iface(state)
        fault = iface.read_robot_fault()
        self.assertEqual(fault["emergency_stop"], 1)
        self.assertEqual(fault["error_code"], 0)
        self.assertEqual(fault["fsm"], 5)
        self.assertEqual(fake.error_calls, 0)
        iface.read_robot_fault()
        self.assertEqual(fake.state_calls, 1)

    def test_error_text_is_read_once_per_code(self):
        state = ["0", "0", "1", "88", "2", "0", "0", "1"]
        iface, fake = self._iface(state)
        first = iface.read_robot_fault()
        self.assertEqual(first["error_text"], "joint acceleration")
        self.assertEqual(fake.error_calls, 1)
        iface._fault_mono = 0.0
        iface.read_robot_fault()
        self.assertEqual(fake.error_calls, 1)


class RecordScriptTest(unittest.TestCase):
    def test_launch_honors_publish_joint_states_in_pendant_mode(self):
        launch = Path(__file__).resolve().parents[1] / "launch" / "record_site.launch.py"
        text = launch.read_text(encoding="utf-8")
        self.assertIn("def _publish_joints", text)
        self.assertIn("if not _publish_joints(context):", text)
        self.assertIn('"publish_joint_states": _publish_joints(context)', text)

    def test_dry_run_writes_the_menu_choices(self):
        script = Path(__file__).resolve().parents[3] / "scripts" / "record.sh"
        self.assertTrue(script.is_file())
        import tempfile
        destination = tempfile.TemporaryDirectory()
        self.addCleanup(destination.cleanup)
        out = Path(destination.name)
        import subprocess

        completed = subprocess.run(
            [
                str(script),
                "--mode",
                "pendant",
                "--joints",
                "n",
                "--topics",
                "motion",
                "--dry-run",
                "-o",
                str(out),
                "-n",
                "sample",
            ],
            check=False,
            capture_output=True,
            text=True,
        )
        self.assertEqual(completed.returncode, 0, completed.stderr)
        self.assertIn("publish_joint_states:=false", completed.stdout)
        self.assertIn("本机关节发布 none", completed.stdout)
        yaml = (out / "sample" / "recorder.yaml").read_text(encoding="utf-8")
        self.assertIn("pre_trigger_seconds: 10.0", yaml)
        self.assertIn("post_trigger_seconds: 2.0", yaml)


if __name__ == "__main__":
    unittest.main()
