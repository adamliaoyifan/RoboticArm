#!/usr/bin/env python3
"""URDF Mid-360S frames exist: CAD mount, measured optical seat, handbook IMU."""

import os
import unittest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
MOUNT = os.path.join(ROOT, "urdf", "eef_sensor_mount.urdf.xacro")
ORIGIN = os.path.join(ROOT, "config", "mid360_origin.xacro")
ADAPTER = os.path.join(ROOT, "config", "eef_mount_adapter_origin.xacro")


class TestLivoxUrdfFrames(unittest.TestCase):
    def test_origin_numbers(self):
        with open(ORIGIN, encoding="utf-8") as handle:
            text = handle.read()
        self.assertIn(
            'name="livox_optical_xyz" value="-0.00340800 0.00018100 0.04687600"',
            text,
        )
        self.assertIn(
            'name="livox_optical_rpy" value="-0.00443320 -0.07255060 0.00791290"',
            text,
        )
        self.assertIn('name="livox_imu_xyz" value="0.01100 0.02329 -0.04412"', text)
        self.assertIn(
            'name="mid360_mount_xyz" value="0.022000 0.103000 0.038000"',
            text,
        )
        self.assertIn(
            'name="mid360_mount_rpy" value="0.00000000 1.57079633 1.57079633"',
            text,
        )

    def test_adapter_origin_realizes_icp_livox(self):
        with open(ADAPTER, encoding="utf-8") as handle:
            text = handle.read()
        self.assertIn(
            'name="adapter_mount_xyz" value="0.021734 -0.033926 0.082591"',
            text,
        )
        self.assertIn(
            'name="adapter_mount_rpy" value="1.51187936 -0.01424906 3.13751341"',
            text,
        )

    def test_mount_declares_livox_chain(self):
        with open(MOUNT, encoding="utf-8") as handle:
            text = handle.read()
        for name in (
            "mid360_mount_frame",
            "livox_frame",
            "livox_imu_frame",
            "livox_optical_joint",
            "livox_imu_joint",
        ):
            self.assertIn(name, text)
        self.assertIn("mid360_origin.xacro", text)
        self.assertIn('<box size="0.065 0.065 0.060"/>', text)
        collision = text.split('<link name="mid360_mount_frame">', 1)[1]
        collision = collision.split("</link>", 1)[0]
        self.assertIn("<collision>", collision)

    def test_gazebo_spawn_strips_mid360_collision(self):
        import importlib.util
        import xml.etree.ElementTree as ET
        path = os.path.join(ROOT, "scripts", "gazebo_urdf_utils.py")
        spec = importlib.util.spec_from_file_location("gazebo_urdf_utils", path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        urdf = """<robot name="t">
          <link name="suction_panel"><collision><box/></collision></link>
          <link name="mid360_mount_frame"><collision><box/></collision></link>
          <link name="camera_link"><collision><box/></collision></link>
          <link name="eef_mount_adapter"><collision><mesh/></collision></link>
        </robot>"""
        root = ET.fromstring(module.gazebo_urdf_from_robot_description(urdf))
        by_name = {link.get("name"): link for link in root.findall("link")}
        self.assertEqual(list(by_name["mid360_mount_frame"]), [])
        self.assertEqual(list(by_name["suction_panel"]), [])
        self.assertEqual(len(list(by_name["camera_link"])), 1)
        self.assertEqual(len(list(by_name["eef_mount_adapter"])), 1)

    def test_sim_gpu_lidar_on_mount(self):
        with open(MOUNT, encoding="utf-8") as handle:
            text = handle.read()
        self.assertIn('type="gpu_lidar"', text)
        self.assertIn("<topic>livox/scan</topic>", text)
        self.assertIn("<gz_frame_id>livox_frame</gz_frame_id>", text)
        self.assertIn("${livox_optical_xyz}", text)
        self.assertNotIn('type="imu"', text)

    def test_sim_lidar_handbook_fov(self):
        with open(ORIGIN, encoding="utf-8") as handle:
            text = handle.read()
        self.assertIn('name="livox_sim_v_min" value="-0.12217305"', text)
        self.assertIn('name="livox_sim_v_max" value="0.90757121"', text)
        self.assertIn('name="livox_sim_range_min" value="0.1"', text)
        self.assertIn('name="livox_sim_range_max" value="40.0"', text)
        self.assertIn('name="livox_sim_update_hz" value="10.0"', text)
        self.assertIn('name="livox_sim_h_samples" value="720"', text)
        self.assertIn('name="livox_sim_v_samples" value="128"', text)


if __name__ == "__main__":
    unittest.main()
