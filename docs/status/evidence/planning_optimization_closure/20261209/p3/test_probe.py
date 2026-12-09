import json
import math
import unittest
from continuous_ik_probe import steps

class GeometryTests(unittest.TestCase):
    def test_endpoint_exact(self):
        points,count=steps((0,0,0),(.005,0,0),.002,320)
        self.assertEqual(count,3);self.assertEqual(points[-1],(.005,0,0))
    def test_spacing(self):
        start=(1.,2.,3.);points,_=steps(start,(1.05,2.01,3.02),.002,320)
        self.assertLessEqual(max(math.dist(a,b) for a,b in zip([start]+points,points)),.002+1e-12)
    def test_cap_preserves_incomplete(self):
        points,count=steps((0,0,0),(1.,0,0),.002,20)
        self.assertEqual(len(points),20);self.assertEqual(count,500);self.assertNotEqual(points[-1],(1.,0,0))
    def test_numpy_diagnostic_json(self):
        import numpy as np
        self.assertEqual(json.dumps(bool(np.float64(.3)>.25)),'true')

if __name__=='__main__':unittest.main()
