"""Offline behavior checks with real Humble message types and no hardware."""
import asyncio
import json
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, AsyncMock

import numpy as np
from luggage_msgs.msg import YoloBox, YoloDetections
from sensor_msgs.msg import Image, PointCloud2, PointField
from std_msgs.msg import String
from uld_occ_observer.srv import GetSnapshot, ReleaseSnapshot, ReadSurface

from previews import SurfaceReader, lidar_xyz, take_frame
from server import Dashboard


class DashboardTests(unittest.IsolatedAsyncioTestCase):
    def test_idle_graph_and_stale_data(self):
        node = Mock()
        dashboard = Dashboard(node, None)
        self.assertTrue(node.create_subscription.called)
        for call in node.create_subscription.call_args_list:
            self.assertNotIn(call.args[0], (Image, PointCloud2))
        dashboard.receive('mask', String(data='reason=REFUSED: TF_WAIT_TIMEOUT: JOINT_GAP'))
        dashboard.receive('yolo', YoloDetections(image_width=1920, image_height=1080,
                          detections=[YoloBox(bbox=[11, 22, 33, 44], confidence=.89)]))
        data = json.loads(json.dumps(dashboard.status()))
        self.assertEqual(data['yolo']['boxes'][0]['rect'], [11, 22, 33, 44])
        self.assertIn('JOINT_GAP', data['mask'])
        dashboard.arrivals['mask'][-1] -= 3
        self.assertNotIn('mask', dashboard.status())

    async def test_dynamic_subscription_cleanup(self):
        node = Mock()
        task = asyncio.create_task(take_frame(node, 'rgb'))
        await asyncio.sleep(0)
        callback = node.create_subscription.call_args.args[2]
        frame = Image()
        callback(frame)
        callback(Image())
        self.assertIs(await task, frame)
        node.destroy_subscription.assert_called_once_with(node.create_subscription.return_value)
        node.reset_mock()
        with self.assertRaises(asyncio.TimeoutError):
            await take_frame(node, 'lidar')
        node.destroy_subscription.assert_called_once_with(node.create_subscription.return_value)

    def test_lidar_sampling_and_padding(self):
        values = np.arange(4*3010*3, dtype='<f4').reshape(4,3010,3)
        msg = PointCloud2(height=4, width=3000, row_step=3010*12, point_step=12,
                          fields=[PointField(name=name, offset=i*4, datatype=7, count=1)
                                  for i,name in enumerate('xyz')], data=values.tobytes())
        sample = np.frombuffer(lidar_xyz(msg), '<f4').reshape(-1,3)
        np.testing.assert_array_equal(sample, values[:,:3000].reshape(-1,3)[::4])

    async def test_surface_only_and_release_on_invalidation(self):
        geometry = SimpleNamespace(width=1., length=2., floor_z=.5, height=2., geometry_hash='g')
        reader = SurfaceReader(Mock(), geometry, 1.)
        lease = GetSnapshot.Response(handle='h')
        lease.validity.state = 'VALID'
        lease.identity.geometry_hash = 'g'
        page = ReadSurface.Response(identity=lease.identity, validity=lease.validity, done=True,
                                    x=[0,1], y=[0,0], has_occupied=[False, True], top_z=[0., 1.])
        reader.call = AsyncMock(side_effect=[lease, page, None])
        data, _ = await reader.read()
        self.assertTrue(data.startswith(b'\x89PNG'))
        self.assertEqual([c.args[0] for c in reader.call.await_args_list],
                         [GetSnapshot, ReadSurface, ReleaseSnapshot])
        page.validity = type(lease.validity)(state='INVALID')
        reader.call = AsyncMock(side_effect=[lease, page, None])
        with self.assertRaisesRegex(ValueError, '失效'):
            await reader.read()
        reader.call.assert_awaited_with(ReleaseSnapshot, handle='h')


if __name__ == '__main__':
    unittest.main()
