"""ST09 Gazebo ground-truth envelopes."""
from pathlib import Path
import tempfile
import unittest

from luggage_description.frame_contracts import ContractError
from test_frame_migration_tools import EXPECTED, dump_fixture


class DumpWiringTools(unittest.TestCase):
    """ST09 g4 F23: GT envelopes and versioned layout metadata."""

    def setUp(self):
        from luggage_description.scene_tf_config_utils import (
            load_scene_tf_config, resolve_scene_tf_config_path)
        self.cfg = load_scene_tf_config(resolve_scene_tf_config_path())
        self.scene_path = resolve_scene_tf_config_path()

    def test_gt_envelope_write_read_and_marker(self):
        from luggage_description.runtime_identity import scene_revision_from_path
        from luggage_description.scene_tf_config_utils import (
            _compose, container_in_base_link, container_inner_floor_z,
            xyz_base_link_to_world)
        from luggage_gazebo.place_gt_dump import (
            write_gt_dump, read_gt_dump)
        from luggage_description.frame_dump import world_marker_payload
        revision = scene_revision_from_path(self.scene_path)
        size = [0.55, 0.40, 0.26]
        center_container = [0.1, -0.2, container_inner_floor_z(self.cfg) + size[2] / 2]
        center_base, rpy_base = _compose(
            *container_in_base_link(self.cfg), center_container, [0.0, 0.0, 0.2])
        box = dict(scene_revision=revision, request_id="gt-1",
                   box_center_base=center_base, box_size_wdh=size,
                   box_yaw_base=rpy_base[2], resolution=0.1)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "gt_place_dump_v2.json"
            dump = write_gt_dump(str(path), self.cfg, **box)
            self.assertEqual(dump["record_kind"], "gt_reference")
            self.assertEqual(dump["pose_profile"], "slot")
            again = read_gt_dump(
                str(path), scene_revision=revision,
                geometry_hash=dump["geometry_hash"], request_id="gt-1",
                map_revision=dump["map_revision"])
            marker = world_marker_payload(
                again, scene_revision=revision,
                geometry_hash=dump["geometry_hash"], request_id="gt-1",
                map_revision=dump["map_revision"])
            self.assertEqual(marker["record_kind"], "gt_reference")
            self.assertEqual(marker["frame_id"], "world")
            for actual, expected in zip(again["pose"]["position"], center_container):
                self.assertAlmostEqual(actual, expected)
            center_world = xyz_base_link_to_world(self.cfg, center_base)
            for actual, expected in zip(marker["position"], center_world):
                self.assertAlmostEqual(actual, expected)
            with self.assertRaises(FileExistsError):
                write_gt_dump(str(path), self.cfg, **box)

    def test_gt_reader_rejects_measured_records(self):
        from luggage_description.frame_dump import write_dump
        measured = dump_fixture()
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "measured.json"
            write_dump(str(path), measured, **EXPECTED)
            from luggage_gazebo.place_gt_dump import read_gt_dump
            with self.assertRaises(ContractError):
                read_gt_dump(
                    str(path), scene_revision=EXPECTED["scene_revision"],
                    geometry_hash=EXPECTED["geometry_hash"],
                    request_id=EXPECTED["request_id"],
                    map_revision=EXPECTED["map_revision"])
