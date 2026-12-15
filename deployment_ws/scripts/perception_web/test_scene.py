"""Offline checks for the web viewer. No graph, hardware or command topics."""
import unittest
from types import SimpleNamespace

import numpy as np
import yaml

from scene import ROOT, Scene, ordered_angles, project_opening


class SceneTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        site = ROOT/'src/luggage_description/config/scene_tf_site_20261210.yaml'
        cls.model = Scene(site, yaml.safe_load(site.read_text()))

    def test_site_layout_and_assets(self):
        model = self.model
        frames = model.matrices(model.home)
        relative = np.linalg.inv(frames['elfin_base_link']) @ frames['container_link']
        np.testing.assert_allclose(relative[:3,3], model.meta['xyz'], atol=1e-6)
        np.testing.assert_allclose(relative[:3,3], [.04374531,-1.65879844,-.85918361], atol=1e-6)
        links = {name for name, size in model.parts if size >= 9}
        self.assertTrue({'container_link','pedestal','suction_panel','elfin_link6',
                         'mid360_mount_frame','camera_link'} <= links)
        self.assertTrue(np.isfinite(np.frombuffer(model.binary, '<f4')).all())

    def test_joint_order_and_missing_values(self):
        names = self.model.names
        msg = SimpleNamespace(name=names[::-1], position=[6,5,4,3,2,1])
        self.assertEqual(ordered_angles(msg,names),[1,2,3,4,5,6])
        msg.position[1] = np.nan
        with self.assertRaises(ValueError):
            ordered_angles(msg,names)
        msg.position.pop()
        with self.assertRaises(ValueError):
            ordered_angles(msg,names)

    def test_optical_projection(self):
        info = SimpleNamespace(width=100,height=100,distortion_model='plumb_bob',
                               k=[50.,0,50,0,50,50,0,0,1],d=[0.]*5)
        source = np.zeros((100,100,3),np.uint8)
        corners = np.array([[-1,-1,2],[1,-1,2],[1,1,2],[-1,1,2]],float)
        out,n = project_opening(source,corners,info)
        self.assertEqual(n,4)
        self.assertTrue(out[25,25].any())
        self.assertFalse(source.any())
        self.assertEqual(project_opening(source,-corners,info)[1],0)


if __name__ == '__main__':
    unittest.main()
