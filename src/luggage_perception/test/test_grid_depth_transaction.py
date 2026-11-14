"""Real Store ownership of the unchanged depth kernel, without ROS or GT."""
from dataclasses import replace
import math
import unittest

import numpy as np

from luggage_perception.cargo_volume_mapper import CargoVolumeMapper, FREE, OCCUPIED, UNKNOWN
from luggage_perception.occupancy_map_store import (
    MapUpdate, OccupancyMapStore, SnapshotIdentity, UpdateKind, UpdateStatus,
)


def mapper(resolution=.02, center=(0., 0., .1), yaw=0.):
    return CargoVolumeMapper((.2, .2, .2), center, yaw, resolution)


def store(resolution=.02):
    return OccupancyMapStore(mapper(resolution), clock_ns=lambda: 10**9,
                             epoch='73528fe6e0f3480798d8454f6ec17591')


def acquisition(owner, n=0, **changes):
    stamp = 10**9 + n
    values = dict(operation_id='depth-%d' % n,
        kind=UpdateKind.INTEGRATE_DEPTH_VIEW,
        geometry_hash=owner.mapper.geometry_hash,
        points=[(0., .005, .105)], origin=(-.3, .005, .105),
        stamp_key=('rgbd', 'camera_optical', stamp),
        acquisition_stamp_ns=stamp, settled=True, schema_version=1,
        sensor_modality='rgbd', sensor_frame='camera_optical')
    values.update(changes)
    return MapUpdate(**values)


def state(owner, point):
    m = owner.mapper
    ijk = m._local_to_voxel(*m._world_to_local(*point))
    return m.state_at(m._index(*ijk))


def frozen(owner):
    m = owner.mapper
    return (bytes(m._grid), bytes(m._sensor_seen), tuple(m._sensor_values),
            owner.snapshot(), owner.lifecycle.record,
            owner._query_registry._generations[0].identity)


class TestDepthTransactions(unittest.TestCase):
    def test_native_analytic_ray_states_and_frozen_provenance(self):
        for resolution in (.01, .02, .05):
            with self.subTest(resolution=resolution):
                owner = store(resolution)
                old = owner.snapshot()
                for n in range(5):
                    update = acquisition(owner, n)
                    result = owner.apply_update(update)
                    self.assertTrue(result.accepted, result)
                    self.assertEqual(result.snapshot.acquisition_stamp_ns, 10**9+n)
                    self.assertEqual(result.snapshot.map_source, 'measured')
                    self.assertEqual(result.details['sensor_frame'], 'camera_optical')
                self.assertEqual(state(owner, (0., .005, .105)), OCCUPIED)
                self.assertEqual(state(owner, (.075, .005, .105)), UNKNOWN)
                self.assertEqual(state(owner, (-.075, .005, .105)), FREE)
                # Independent exact row oracle for this axis-aligned measured ray.
                m = owner.mapper
                expected = bytearray(len(m._grid))
                ix, iy, iz = int(.1/resolution), int(.105/resolution), int(.105/resolution)
                for x in range(ix):
                    expected[x+m.nx*(iy+m.ny*iz)] = FREE
                expected[ix+m.nx*(iy+m.ny*iz)] = OCCUPIED
                self.assertEqual(m._grid, expected)
                self.assertEqual(old.acquisition_stamp_ns, 0)
                self.assertNotEqual(old.identity, owner.snapshot().identity)
                self.assertEqual(owner.lifecycle.record.last_integrated_stamp_ns, 10**9+4)
                self.assertEqual(owner.lifecycle.record.state, 'VALID')
                with owner.acquire_query_snapshot() as query:
                    source = owner.operation_source(query, scene_revision='scene')
                    self.assertEqual(source.epoch, '73528fe6e0f3480798d8454f6ec17591')
                    self.assertEqual(source.last_integrated_stamp_ns, 10**9+4)
                    self.assertEqual(query.grid.resolution, resolution)

    def test_outside_endpoint_only_clears_measured_native_grid_prefix(self):
        for resolution in (.01, .02, .05):
            owner = store(resolution)
            for n in range(5):
                result = owner.apply_update(acquisition(owner, n,
                    points=[(.1, .005, .105)]))
                self.assertTrue(result.accepted)
                self.assertEqual(result.details['depth_detail']['hits'], 0)
            # Endpoint is on the upper half-open grid boundary, outside native
            # cells. Its measured prefix traverses the final interior cell.
            self.assertEqual(state(owner, (.095, .005, .105)), FREE)
            self.assertEqual(state(owner, (-.075, .005, .105)), FREE)

    def test_exact_retry_conflict_and_sensor_namespaced_dedup(self):
        owner = store()
        update = acquisition(owner)
        self.assertTrue(owner.apply_update(update).accepted)
        before = frozen(owner)
        replay = owner.apply_update(replace(update,
            expected_snapshot=SnapshotIdentity('ignored-retry-premise', 999, 'changed')))
        self.assertEqual(replay.status, UpdateStatus.ALREADY_PROCESSED)
        self.assertEqual(before, frozen(owner))
        conflict = owner.apply_update(replace(update, points=[(.03, .005, .105)]))
        self.assertEqual(conflict.reason, 'OPERATION_ID_CONFLICT')
        duplicate = owner.apply_update(replace(update, operation_id='new-id'))
        self.assertEqual(duplicate.reason, 'STAMP_ALREADY_INTEGRATED')
        self.assertEqual(before, frozen(owner))
        second = replace(update, operation_id='lidar-same-time',
            sensor_modality='lidar', sensor_frame='livox_frame',
            stamp_key=('lidar', 'livox_frame', 10**9))
        self.assertTrue(owner.apply_update(second).accepted)
        camera_two = replace(update, operation_id='second-camera-same-time',
            sensor_frame='second_camera_optical',
            stamp_key=('rgbd', 'second_camera_optical', 10**9))
        self.assertTrue(owner.apply_update(camera_two).accepted)

    def test_invalid_inputs_have_no_mutation_or_consumed_id(self):
        invalid = [dict(sensor_modality='unknown'), dict(sensor_frame=''),
            dict(origin=(0., float('nan'), 0.)), dict(origin=(1., 2.)),
            dict(points=[1., 2., 3.]), dict(points=[]),
            dict(points=[(float('nan'), 0., 0.)]),
            dict(points=[(-.2, 0., .1)]),  # ends before the aperture
            dict(stamp_key=('rgbd', 'camera_optical', 123)),
            dict(acquisition_stamp_ns=0), dict(settled=False),
            dict(minimum_z=.05), dict(schema_version=99),
            dict(expected_snapshot=SnapshotIdentity('other-epoch', 0, '')),
            dict(expected_snapshot=SnapshotIdentity(
                '73528fe6e0f3480798d8454f6ec17591', 999, '')),
            dict(expected_snapshot=SnapshotIdentity(
                '73528fe6e0f3480798d8454f6ec17591', 0, 'foreign-content')),
            dict(geometry_hash='foreign-hull')]
        for changes in invalid:
            with self.subTest(changes=changes):
                owner = store()
                before = frozen(owner)
                result = owner.apply_update(acquisition(owner, **changes))
                self.assertFalse(result.accepted, result)
                self.assertEqual(before, frozen(owner))
                self.assertTrue(owner.apply_update(acquisition(owner)).accepted)

    def test_reset_refuses_previous_epoch_observation(self):
        owner = store()
        previous = owner.snapshot().identity
        reset = MapUpdate('reset', UpdateKind.RESET)
        self.assertTrue(owner.apply_update(reset).accepted)
        before = frozen(owner)
        result = owner.apply_update(acquisition(owner, expected_snapshot=previous))
        self.assertEqual(result.reason, 'EPOCH_MISMATCH')
        self.assertEqual(before, frozen(owner))

    def test_transformed_mapper_keeps_identical_native_cells(self):
        a = store()
        b = OccupancyMapStore(mapper(.02, (2., 3., 1.1), math.pi/2),
                              clock_ns=lambda: 10**9)
        for n in range(5):
            self.assertTrue(a.apply_update(acquisition(a, n)).accepted)
            self.assertTrue(b.apply_update(acquisition(b, n,
                points=[(1.995, 3., 1.105)],
                origin=(1.995, 2.7, 1.105))).accepted)
        self.assertEqual(a.mapper._grid, b.mapper._grid)
        self.assertEqual(a.mapper._sensor_seen, b.mapper._sensor_seen)


if __name__ == '__main__':
    unittest.main()
