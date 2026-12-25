#!/usr/bin/env python3
"""URDF Mid-360S frames exist: CAD mount, measured optical seat, handbook IMU."""

import os
import unittest
import xml.etree.ElementTree as ET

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

    def test_livox_frame_remains_on_the_calibrated_mount(self):
        root = ET.parse(MOUNT)
        self.assertIsNone(root.find('.//sensor'))
        optical = root.find(".//joint[@name='livox_optical_joint']")
        self.assertEqual(optical.get('type'), 'fixed')
        self.assertEqual(optical.find('parent').get('link'), 'mid360_mount_frame')
        self.assertEqual(optical.find('child').get('link'), 'livox_frame')
        self.assertEqual(optical.find('origin').attrib,
                         dict(xyz="${livox_optical_xyz}", rpy="${livox_optical_rpy}"))


if __name__ == "__main__":
    unittest.main()
