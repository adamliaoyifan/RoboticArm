"""Exact obstacle-union partition and actual inflated private-scene consumer."""
import copy
import json
import math
from types import SimpleNamespace

import numpy as np
import pytest
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, PlanningScene
from rclpy.serialization import deserialize_message
from shape_msgs.msg import SolidPrimitive

from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.placement_prior.snapshot import build_private_snapshot, COLUMN_PREFIX
from luggage_planning.placement_prior.surface import ConfirmedSurface
from luggage_planning.placement_prior.volume import blocked_volume_runs


def evidence(states, active=None, *, ceiling=None):
    nz, ny, nx = states.shape
    ceiling = nz*.1 if ceiling is None else ceiling
    record = dict(frame_id='container_link', scene_revision='s', geometry_hash='g',
                  map_revision=1, resolution_m=.1, origin_xy_container=[-.3, -.2],
                  floor_z_container=.53, ceiling_z_container=.53+ceiling,
                  state=[['unknown']*ny for _ in range(nx)],
                  surface_z_container=[[None]*ny for _ in range(nx)])
    surface = ConfirmedSurface(json.dumps(record).encode(), b'surface',
                               json.dumps(dict(acquisition_stamp_ns=42)).encode())
    volume = SimpleNamespace(success=True, frame_id='container_link', scene_revision='s',
        geometry_hash='g', map_revision=1, acquisition_stamp_ns=42, map_source='measured',
        occupancy_confirmed=True, has_pending_changes=False, dimensions_xyz=(nx, ny, nz),
        resolution_m=.1, origin_container=(-.3, -.2, .53), states=states.ravel().tolist(),
        active=(np.ones_like(states, dtype=bool) if active is None else active).ravel().tolist())
    return surface, volume


def cells(boxes, volume):
    covered = set()
    for center, size in boxes:
        lower = np.rint((np.array(center)-np.array(size)/2-volume.origin_container)/.1).astype(int)
        upper = np.rint((np.array(center)+np.array(size)/2-volume.origin_container)/.1).astype(int)
        for x in range(lower[0], upper[0]):
            for y in range(lower[1], upper[1]):
                for z in range(lower[2], upper[2]):
                    assert (z, y, x) not in covered, 'partition overlaps'
                    covered.add((z, y, x))
    return covered


@pytest.mark.parametrize('seed', range(24))
def test_partition_exactly_preserves_random_nonrectangular_unknown_occupied_free_inactive(seed):
    rng = np.random.default_rng(seed)
    states = rng.integers(0, 3, size=(5, 4, 6))
    active = rng.random(states.shape) > .2
    surface, volume = evidence(states, active)
    before = copy.deepcopy(vars(volume))
    boxes = blocked_volume_runs(volume, surface)
    expected = set(map(tuple, np.argwhere(active & (states != 1))))
    assert cells(boxes, volume) == expected
    assert vars(volume) == before
    assert blocked_volume_runs(volume, surface) == boxes


def test_solid_block_merges_to_one_box_and_clips_partial_ceiling():
    surface, volume = evidence(np.zeros((5, 4, 6), dtype=int), ceiling=.45)
    boxes = blocked_volume_runs(volume, surface)
    assert len(boxes) == 1
    assert boxes[0][0] == pytest.approx((0., 0., .755))
    assert boxes[0][1] == pytest.approx((.6, .4, .45))


def test_xy_hole_and_vertical_free_layer_remain_open():
    states = np.zeros((5, 4, 6), dtype=int)
    states[2, :, :] = 1
    states[:, 1, 2] = 1
    surface, volume = evidence(states)
    boxes = blocked_volume_runs(volume, surface)
    assert cells(boxes, volume) == set(map(tuple, np.argwhere(states != 1)))
    assert len(boxes) < 2*23


@pytest.mark.parametrize('margin,vertical', [(0., 0.), (.02, 0.), (.02, .03)])
def test_actual_scene_transform_inflation_union_and_unrelated_state_preserved(margin, vertical):
    states = np.zeros((4, 3, 4), dtype=int)
    states[:, 1, 1] = 1
    states[1, 0, 2] = 1
    surface, volume = evidence(states)
    scene = PlanningScene()
    wall = CollisionObject(id='wall', header=scene.robot_state.joint_state.header)
    wall.header.frame_id = 'world';wall.operation = CollisionObject.ADD
    wall.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[.1]*3)]
    wall.primitive_poses = [Pose()];wall.primitive_poses[0].orientation.w = 1.
    scene.world.collision_objects = [wall]
    scene.robot_state.joint_state.name = ['elfin_joint1']
    scene.robot_state.joint_state.position = [.7]
    before = copy.deepcopy(scene)
    transform = Transform((.2, -.7, .9), (0., 0., math.sqrt(.5), math.sqrt(.5)))
    snapshot = build_private_snapshot(surface, scene, 'model', transform,
        collision_margin_m=margin, vertical_collision_margin_m=vertical, volume=volume)
    result = deserialize_message(snapshot.scene_cdr, PlanningScene)
    # CDR alignment padding is not deterministic; compare every ROS field.
    assert scene == before
    assert result.world.collision_objects[0] == wall
    assert result.robot_state == scene.robot_state
    assert result.allowed_collision_matrix == scene.allowed_collision_matrix
    boxes = blocked_volume_runs(volume, surface)
    objects = result.world.collision_objects[1:]
    assert len(objects) == len(boxes)
    for obj, (center, size) in zip(objects, boxes):
        expected = transform.compose(Transform(center, (0., 0., 0., 1.)))
        pose = obj.primitive_poses[0]
        assert obj.id.startswith(COLUMN_PREFIX+'voxel-')
        assert (pose.position.x, pose.position.y, pose.position.z) == pytest.approx(expected.translation)
        assert (pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w) == pytest.approx(expected.quaternion_xyzw)
        assert obj.primitives[0].dimensions == pytest.approx(np.array(size)+2*np.array([margin, margin, vertical]))
    # Independent union oracle: every blocked individual cell, with the same
    # one-time inflation, versus the emitted merged boxes. Probe at all cell
    # boundaries plus interior midpoints, including the holes.
    original = [(np.array(volume.origin_container)+(np.array([x,y,z])+.5)*.1,
                 np.array([.1]*3)) for z,y,x in np.argwhere(states != 1)]
    points = np.array(np.meshgrid(np.arange(-.32, .13, .025),
        np.arange(-.22, .13, .025), np.arange(.51, .96, .025), indexing='ij')).reshape(3,-1).T
    def occupied(items):
        hit = np.zeros(len(points), dtype=bool)
        for center, size in items:
            half = np.array(size)/2+np.array([margin, margin, vertical])
            hit |= np.all(np.abs(points-center) <= half+1e-12, axis=1)
        return hit
    assert np.array_equal(occupied(original), occupied(boxes))


def evidence_res(states, active=None, *, resolution=0.02, ceiling=None):
    nz, ny, nx = states.shape
    ceiling = nz * resolution if ceiling is None else ceiling
    record = dict(frame_id='container_link', scene_revision='s', geometry_hash='g',
                  map_revision=1, resolution_m=resolution, origin_xy_container=[-.3, -.2],
                  floor_z_container=.53, ceiling_z_container=.53 + ceiling,
                  state=[['unknown'] * ny for _ in range(nx)],
                  surface_z_container=[[None] * ny for _ in range(nx)])
    surface = ConfirmedSurface(json.dumps(record).encode(), b'surface',
                               json.dumps(dict(acquisition_stamp_ns=42)).encode())
    volume = SimpleNamespace(success=True, frame_id='container_link', scene_revision='s',
        geometry_hash='g', map_revision=1, acquisition_stamp_ns=42, map_source='measured',
        occupancy_confirmed=True, has_pending_changes=False, dimensions_xyz=(nx, ny, nz),
        resolution_m=resolution, origin_container=(-.3, -.2, .53), states=states.ravel().tolist(),
        active=(np.ones_like(states, dtype=bool) if active is None else active).ravel().tolist())
    return surface, volume


def cells_res(boxes, volume):
    res = volume.resolution_m
    covered = set()
    for center, size in boxes:
        lower = np.rint((np.array(center) - np.array(size) / 2 - volume.origin_container) / res).astype(int)
        upper = np.rint((np.array(center) + np.array(size) / 2 - volume.origin_container) / res).astype(int)
        for x in range(lower[0], upper[0]):
            for y in range(lower[1], upper[1]):
                for z in range(lower[2], upper[2]):
                    assert (z, y, x) not in covered, 'partition overlaps'
                    covered.add((z, y, x))
    return covered


def test_conservative_z_slit_closing_closes_4cm_ring_slits_keeps_6cm_and_boundaries_open():
    # 2 cm grid: 18 Z layers (36 cm)
    # col (0,0): blocked z=0..2, 2cm free slit z=3, blocked z=4..6, 4cm free slit z=7..8,
    #            blocked z=9, 6cm free gap z=10..12, blocked z=13..14, open free top z=15..17.
    states = np.ones((18, 1, 3), dtype=int)  # FREE everywhere initially
    active = np.ones((18, 1, 3), dtype=bool)
    # col x=0: internal slits of 2cm, 4cm, and 6cm + free top
    states[0:3, 0, 0] = 0
    states[4:7, 0, 0] = 2
    states[9:10, 0, 0] = 0
    states[13:15, 0, 0] = 0
    # col x=1: open free bottom (z=0..1), blocked z=2..4, 2cm INACTIVE gap z=5, blocked z=6..8
    states[2:5, 0, 1] = 0
    active[5, 0, 1] = False
    states[5, 0, 1] = 1
    states[6:9, 0, 1] = 0
    # col x=2: solid blocked z=0..17 except 10cm free gap z=5..9
    states[:, 0, 2] = 0
    states[5:10, 0, 2] = 1

    surface, volume = evidence_res(states, active, resolution=0.02)
    boxes = blocked_volume_runs(volume, surface)
    covered = cells_res(boxes, volume)

    expected_blocked = set(map(tuple, np.argwhere(active & (states != 1))))
    # Strict physical conservatism: every blocked cell MUST stay covered
    assert expected_blocked.issubset(covered)
    # Inactive cell must NEVER be covered or bridged
    assert (5, 0, 1) not in covered
    # Col x=0: z=3 (2cm) and z=7,8 (4cm) closed; z=10..12 (6cm) and z=15..17 (free top) remain open
    assert {(3, 0, 0), (7, 0, 0), (8, 0, 0)}.issubset(covered)
    assert {(10, 0, 0), (11, 0, 0), (12, 0, 0), (15, 0, 0), (16, 0, 0), (17, 0, 0)}.isdisjoint(covered)
    # Col x=1: free bottom z=0..1 remains open
    assert {(0, 0, 1), (1, 0, 1)}.isdisjoint(covered)
    # Col x=2: 10cm free gap z=5..9 remains open
    assert all((z, 0, 2) not in covered for z in range(5, 10))


@pytest.mark.parametrize('seed', range(12))
def test_random_2cm_volume_closing_is_strictly_conservative_superset(seed):
    rng = np.random.default_rng(seed)
    states = rng.integers(0, 3, size=(12, 5, 6))
    active = rng.random(states.shape) > 0.15
    surface, volume = evidence_res(states, active, resolution=0.02)
    boxes = blocked_volume_runs(volume, surface)
    covered = cells_res(boxes, volume)
    expected_blocked = set(map(tuple, np.argwhere(active & (states != 1))))
    inactive_cells = set(map(tuple, np.argwhere(~active)))
    assert expected_blocked.issubset(covered)
    assert covered.isdisjoint(inactive_cells)
    assert blocked_volume_runs(volume, surface) == boxes


def test_lidar_ring_slits_compress_under_budget_while_excess_boxes_still_refused():
    # Pure-LiDAR-like 2 cm grid: 40x40x30 with alternating 2 cm FREE ring slits -> > 16,000 raw runs,
    # compresses conservatively down to 1 solid box!
    states = np.zeros((30, 40, 40), dtype=int)
    states[1::2, :, :] = 1  # 15 layers of 2cm slits -> 24,000 raw runs without closing
    surface, volume = evidence_res(states, resolution=0.02)
    boxes = blocked_volume_runs(volume, surface)
    assert len(boxes) == 1
    # Uncompressible 3D checkerboard exceeding 20,000 boxes must still raise budget error
    # At resolution=0.10 (no closing), 3D checkerboard of 40x40x26 = 20,800 isolated boxes
    chk = np.ones((26, 40, 40), dtype=int)
    z, y, x = np.indices(chk.shape)
    chk[(x + y + z) % 2 == 0] = 0
    s_big, v_big = evidence_res(chk, resolution=0.10)
    with pytest.raises(ValueError, match='private obstacle budget exceeded'):
        blocked_volume_runs(v_big, s_big)
