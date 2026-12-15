"""Live view behavior with stamped scans, map leases and client inactivity."""
import asyncio
from types import SimpleNamespace
import unittest
from unittest.mock import AsyncMock, Mock

from geometry_msgs.msg import TransformStamped
import numpy as np
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import TransformException

from live_scene import LiveScene, encode_grid


class SceneTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.info = dict(state='VALID', epoch=2, map_revision=3)
        self.dashboard = Mock(last={}, busy=False)
        self.dashboard.status.return_value = dict(occ=self.info)
        self.live = LiveScene(self.dashboard, None, None)
        self.live.want_height = 10.

    def test_height_and_unknown(self):
        binary = encode_grid(np.array([[.1, .4], [0., 1.21]]),
                             np.array([[True, False], [True, True]]))
        self.assertEqual(list(np.frombuffer(binary, '<u2')), [101, 0, 1, 1211])

    def test_stamp_and_no_latest_fallback(self):
        cloud = PointCloud2(height=1, width=1, row_step=12, point_step=12,
                            fields=[PointField(name=k, offset=i*4, datatype=7, count=1)
                                    for i,k in enumerate('xyz')],
                            data=np.array([.1, .2, .3], '<f4').tobytes())
        cloud.header.stamp.sec = 1
        cloud.header.frame_id = 'livox_frame'
        self.live.cloud = cloud
        self.live.surface.geometry.frame_id = 'container_link'
        tf = self.live.tf = Mock()
        transform = TransformStamped()
        transform.transform.translation.z = .8
        tf.lookup_transform.return_value = transform
        _, stamp, points = self.live.cloud_layer(1_100_000_000)
        self.assertEqual(stamp, '1000000000')
        self.assertEqual(tf.lookup_transform.call_args.args[2].nanoseconds, 1_000_000_000)
        np.testing.assert_allclose(np.frombuffer(points, '<f4'), [.1,.2,1.1])
        tf.lookup_transform.side_effect = TransformException('missing')
        self.assertEqual(self.live.cloud_layer(1_200_000_000)[2], b'')
        self.assertEqual(self.live.cloud_layer(5_000_000_000)[2], b'')

    async def test_one_grid_per_revision_and_invalidation(self):
        identity = SimpleNamespace(epoch=2, map_revision=3, last_integrated_stamp_ns=100)
        self.live.surface.grid = AsyncMock(return_value=(
            np.zeros((1,1)), np.ones((1,1), bool), SimpleNamespace(identity=identity)))
        self.live.tick(1.)
        self.live.tick(1.2)
        await self.live.pending
        self.live.tick(2.)
        self.live.surface.grid.assert_awaited_once()
        self.assertEqual(self.live.key, '2/3')
        self.info['state'] = 'INVALID'
        self.live.tick(3.)
        self.assertFalse(self.live.height)

    def test_idle_drops_expensive_stream(self):
        self.live.subscription = sub = Mock()
        self.live.listener = listener = Mock()
        self.live.want_cloud = 4.
        self.live.cloud = Mock()
        self.live.tick(12.)
        self.dashboard.node.destroy_subscription.assert_called_once_with(sub)
        listener.unregister.assert_called_once()
        self.assertIsNone(self.live.cloud)


if __name__ == '__main__':
    unittest.main()
