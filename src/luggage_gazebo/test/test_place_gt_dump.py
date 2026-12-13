#!/usr/bin/env python3
"""Unit tests for place GT occupancy image and interior cloud."""

from __future__ import division

import copy
import itertools
import math
import os
import tempfile
import unittest

import numpy as np

from luggage_description.scene_tf_config_utils import (
    container_inner_chamfer,
    container_inner_floor_z,
    container_opening_aperture_corners_in_container,
    load_scene_tf_config,
    origin_in_world,
    point_inside_container_inner_hull_container,
    resolve_scene_tf_config_path,
    xyz_world_to_base_link,
    yaw_world_to_base_link,
)
from luggage_gazebo.place_gt_dump import (
    build_place_gt,
    build_pack_layout,
    container_aperture_wireframe_world,
    container_wireframe_world,
    sample_container_inner_cloud,
    write_pack_layout_dump,
    write_ply_xyzrgb,
)


class TestPlaceGtDump(unittest.TestCase):

    def setUp(self):
        self.cfg = load_scene_tf_config(resolve_scene_tf_config_path())
        self.origin_world, self.rpy_world = origin_in_world(self.cfg)
        yaw = self.rpy_world[2]
        c, s = math.cos(yaw), math.sin(yaw)
        self.world_from_container = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])

    def _carryon(self, seq=0, y_container=0.0):
        size = [0.55, 0.40, 0.25]
        center_container = [0.0, y_container, container_inner_floor_z(self.cfg) + size[2] / 2]
        world = self.origin_world + self.world_from_container @ center_container
        return {
            "seq": seq, "catalog_id": "carryon", "size_wdh": size,
            "pose_world": {"position": world.tolist(), "rpy": self.rpy_world},
        }

    def _placed_gt(self, spacing):
        box = self._carryon()
        pose = box["pose_world"]
        return build_place_gt(
            self.cfg, xyz_world_to_base_link(self.cfg, pose["position"]),
            box["size_wdh"], yaw_world_to_base_link(self.cfg, pose["rpy"][2]),
            box_center_world=pose["position"], box_rpy_world=pose["rpy"],
            resolution=0.05, spacing=spacing)

    def _points_in_container(self, points_world):
        return (np.asarray(points_world) - self.origin_world) @ self.world_from_container

    def test_cached_gt_hull_matches_reference_for_all_voxel_centers(self):
        from luggage_gazebo.place_gt_dump import mapper_from_scene
        from luggage_description.scene_tf_config_utils import container_hull_local_inside_fn
        mapper = mapper_from_scene(self.cfg, resolution=0.1)
        reference = container_hull_local_inside_fn(self.cfg)
        for ix, iy, iz in itertools.product(range(mapper.nx), range(mapper.ny), range(mapper.nz)):
            local = mapper._voxel_center_local(ix, iy, iz)
            self.assertEqual(mapper._hull_local_inside(*local), reference(*local))

    def test_container_mapper_is_invariant_under_scene_pose_64_cases(self):
        from luggage_gazebo.place_gt_dump import mapper_from_scene, mark_placed_on_mapper
        cases = itertools.product((0, math.pi/2, math.pi, math.atan2(4,3)),
                                  ((0,0,0), (1.5,-0.4,0.2)), (0.53,0.71), (0,0.3), (0,0.3))
        for index, (yaw, origin, floor, support, box_yaw) in enumerate(cases):
            with self.subTest(case=index):
                config = copy.deepcopy(self.cfg)
                scene = next(t for t in config["static_transforms"] if t["child"] == "container_link")
                scene.update(translation=list(origin), rotation_rpy=[0,0,yaw])
                config["container"]["inner"]["floor_z"] = floor
                center = [0.2, -0.1, floor+support+0.125]
                world = [origin[0]+math.cos(yaw)*center[0]-math.sin(yaw)*center[1],
                         origin[1]+math.sin(yaw)*center[0]+math.cos(yaw)*center[1],
                         origin[2]+center[2]]
                mapper = mapper_from_scene(config, resolution=0.1)
                mark_placed_on_mapper(mapper, config, xyz_world_to_base_link(config,world),
                                      [0.55,0.40,0.25], yaw_world_to_base_link(config,yaw+box_yaw))
                ledger = mapper.commit_ledger()[0]
                for actual, expected in zip(ledger["center"], center):
                    self.assertAlmostEqual(actual, expected, delta=1e-9)
                self.assertAlmostEqual(math.sin(ledger["yaw"]-box_yaw), 0, delta=1e-9)
                self.assertGreater(mapper.stats()["occupied_count"], 0)
        self.assertEqual(index+1, 64)

    def test_occupancy_marks_center_box(self):
        out = self._placed_gt(spacing=0.08)
        self.assertGreater(out["stats"]["occupied_count"], 0)
        self.assertGreater(out["stats"]["free_count"], out["stats"]["occupied_count"])
        self.assertEqual(out["stats"]["unknown_count"], 0)
        self.assertEqual(out["stats"]["committed_box_count"], 1)
        rows = out["occupancy_image"]
        self.assertGreater(len(rows), 1)
        self.assertEqual(len(rows[0][0]), 3)
        surface = out["surface_map"]
        self.assertEqual(surface["state"][surface["nx"] // 2][surface["ny"] // 2],
                         "occupied")

    def test_gt_cloud_has_walls_and_box(self):
        empty = build_place_gt(
            self.cfg, None, None, 0.0, resolution=0.05, spacing=0.12)
        placed = self._placed_gt(spacing=0.12)
        self.assertGreater(empty["stats"]["n_wall_points"], 100)
        self.assertEqual(empty["stats"]["n_box_points"], 0)
        self.assertEqual(empty["stats"]["occupied_count"], 0)
        changed = np.any(placed["occupancy_image"] != empty["occupancy_image"], axis=2)
        self.assertGreater(np.count_nonzero(changed), 10)
        self.assertTrue(changed[changed.shape[0] // 2, changed.shape[1] // 2])
        self.assertGreater(
            placed["stats"]["n_box_points"], empty["stats"]["n_box_points"])
        self.assertEqual(
            placed["stats"]["n_gt_points"],
            placed["stats"]["n_wall_points"] + placed["stats"]["n_box_points"])

    def test_ply_roundtrip_header(self):
        pts = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]]
        rgb = [(255, 0, 0), (0, 255, 0)]
        handle, path = tempfile.mkstemp(suffix=".ply")
        os.close(handle)
        try:
            n = write_ply_xyzrgb(path, pts, rgb)
            self.assertEqual(n, 2)
            with open(path, "rb") as fh:
                text = fh.read(200)
            self.assertIn(b"element vertex 2", text)
            self.assertIn(b"property uchar red", text)
        finally:
            os.remove(path)

    def test_pack_layout_marks_all_boxes_and_free_space(self):
        boxes = [self._carryon(0, -0.3), self._carryon(1, 0.3)]
        one = build_pack_layout(self.cfg, boxes[:1], resolution=0.05, spacing=0.12)
        two = build_pack_layout(self.cfg, boxes, resolution=0.05, spacing=0.12)
        self.assertEqual(two["stats"]["committed_box_count"], 2)
        self.assertGreater(
            two["stats"]["occupied_count"], one["stats"]["occupied_count"])
        self.assertGreater(
            two["stats"]["n_box_points"], one["stats"]["n_box_points"])
        self.assertGreater(two["stats"]["n_free_voxels"], 100)
        self.assertEqual(len(two["boxes"]), 2)
        self.assertEqual(
            two["stats"]["n_gt_points"],
            two["stats"]["n_wall_points"] + two["stats"]["n_box_points"])

    def test_write_pack_layout_dump_files(self):
        dest = tempfile.mkdtemp()
        try:
            meta = write_pack_layout_dump(
                dest, self.cfg, [self._carryon()],
                termination="BIN_FULL")
            for name in (
                "boxes.json", "occupancy_gt.json", "occupancy_gt.png",
                "container_and_boxes.ply", "interior_free.ply", "layout.ply",
                "layout.html", "meta.json",
            ):
                self.assertTrue(os.path.isfile(os.path.join(dest, name)), name)
            self.assertEqual(meta["termination"], "BIN_FULL")
            self.assertEqual(meta["n_boxes"], 1)
            with open(os.path.join(dest, "layout.html"), encoding="utf-8") as handle:
                html = handle.read()
            self.assertIn("mesh3d", html)
            self.assertIn("free interior", html)
            self.assertIn("container hull", html)
            self.assertIn("aperture", html)
        finally:
            import shutil
            shutil.rmtree(dest)

    def test_inner_cloud_is_heptahedron_with_aperture_hole(self):
        spacing = 0.08
        points, colors = sample_container_inner_cloud(self.cfg, spacing=spacing)
        locals_ = self._points_in_container(points)
        floor = container_inner_floor_z(self.cfg)
        floor_pts = [p for p in locals_ if abs(p[2] - floor) < 1e-6]
        self.assertTrue(floor_pts)
        self.assertAlmostEqual(max(p[1] for p in floor_pts),
                               container_inner_chamfer(self.cfg)["floor_y"])
        chamfer_pts = [
            p for p, c in zip(locals_, colors)
            if c == (196, 148, 88)
        ]
        self.assertGreater(len(chamfer_pts), 10)
        corners = container_opening_aperture_corners_in_container(self.cfg)
        opening_x = corners[0][0]
        face = locals_[np.isclose(locals_[:, 0], opening_x)]
        self.assertGreater(len(face), 0)
        ys, zs = np.asarray(corners)[:, 1:].T
        hole = [
            p for p in face
            if min(ys) + spacing < p[1] < max(ys) - spacing
            and min(zs) + spacing < p[2] < max(zs) - spacing
        ]
        self.assertEqual(hole, [])
        edges = container_wireframe_world(self.cfg)
        self.assertGreaterEqual(len(edges), 15)
        self.assertEqual(len(container_aperture_wireframe_world(self.cfg)), 4)

    def test_free_voxels_stay_inside_hull(self):
        layout = build_pack_layout(self.cfg, [], resolution=0.05, spacing=0.12)
        self.assertGreater(len(layout["free_xyz"]), 0)
        self.assertGreater(layout["stats"]["inactive_count"], 0)
        self.assertEqual(layout["stats"]["unknown_count"], 0)
        for local in self._points_in_container(layout["free_xyz"]):
            self.assertTrue(
                point_inside_container_inner_hull_container(local, self.cfg),
                local)


if __name__ == "__main__":
    unittest.main()
