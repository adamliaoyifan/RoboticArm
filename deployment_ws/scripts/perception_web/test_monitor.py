"""Offline conversion and snapshot contract checks, no ROS graph or devices."""
from types import SimpleNamespace
import unittest
import numpy as np
from sensor_msgs.msg import Image, PointCloud2, PointField
from uld_occ_observer.srv import GetSnapshot, ReadSurface, ReadCells
from views import pixels, inside, pack, colored_depth, xyz
from snapshot import read_map


class DisplayTests(unittest.TestCase):
    def test_depth_stride_and_projection(self):
        m = Image(width=1, height=2, encoding='16UC1', step=4,
                  data=[232,3,77,77,0,0,77,77])
        z = pixels(m)
        np.testing.assert_equal(z, [[1], [0]])
        info = SimpleNamespace(width=1, height=2, k=[1,0,0,0,1,0])
        points, colors = colored_depth(np.full((2,1,3), [1,2,3]), z, info)
        np.testing.assert_equal(points, [[0,1,0]])
        self.assertEqual(pack(points,colors)[12:], bytes([3,2,1,255]))

    def test_lidar_and_chamfer(self):
        fields = [PointField(name=name, offset=4*i, datatype=7, count=1)
                  for i,name in enumerate('xyz')]
        cloud = np.array([[0,.8,.6],[0,.8,1],[0,0,0],[np.nan,0,1]], '<f4')
        msg = PointCloud2(width=4,height=1,fields=fields,point_step=12,
                          row_step=48,data=cloud.tobytes())
        g = SimpleNamespace(half_x=.745,half_y=.985,floor_z=.53,ceiling_z=2.117,
            chamfer=SimpleNamespace(side='positive_y',floor_y=.55,wall_y=.985,wall_z=.9))
        np.testing.assert_allclose(inside(xyz(msg), g), [[0,.8,1]])

    def test_lease_and_paged_cells(self):
        g = SimpleNamespace(length=2,width=1,height=1,half_x=1,half_y=.5,
                            geometry_hash='g',floor_z=.5)
        lease = GetSnapshot.Response(handle='lease')
        lease.identity.geometry_hash = 'g'
        lease.validity.state = 'VALID'
        calls = []
        def call(cls, name, **fields):
            calls.append(name)
            request = cls.Request(**fields)
            if cls == GetSnapshot:
                self.assertTrue(request.allow_stale)
                self.assertEqual(request.max_age_ms, 2000)
                return lease
            self.assertEqual(request.handle, 'lease')
            common = dict(identity=lease.identity,validity=lease.validity)
            if cls == ReadSurface:
                return cls.Response(x=[0,1],y=[0,0],has_occupied=[False,True],
                                    top_z=[0.,1.],done=True,**common)
            if cls == ReadCells:
                return cls.Response(states=[2 if request.cursor else 0],
                                    next_cursor=request.cursor+1,done=bool(request.cursor),**common)
        image, binary, _ = read_map(call,g,1.)
        self.assertEqual(image.shape,(1,2,3))
        np.testing.assert_equal(np.frombuffer(binary,'<f4')[:3],[.5,0,1])
        self.assertEqual(calls[-1],'release_snapshot')
        lease.age_ns = 3600000000
        lease.stale = True
        self.assertIn('过期 · 仅预览 · 采集滞后 3.6 s', read_map(call,g,1.)[2])
        self.assertEqual(calls[-1], 'release_snapshot')
        lease.validity.state = 'INVALID'
        with self.assertRaises(ValueError):
            read_map(call,g,1.)
        self.assertEqual(calls[-1],'release_snapshot')


if __name__ == '__main__':
    unittest.main()
