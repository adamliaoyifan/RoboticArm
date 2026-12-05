import unittest
import numpy as np
from straight_place.insert_shift_blend import blend_corner


class CornerBlendTests(unittest.TestCase):
    def paths(self):
        u=np.linspace(0,1,151);s=10*u**3-15*u**4+6*u**5
        a=np.zeros((151,6));b=a.copy();a[:,0]=-.1*(1-s);b[:,1]=.1*s
        return a,b

    def test_continuous_shorter_validated_splice(self):
        a,b=self.paths();calls=[]
        def tcp(q):return np.r_[q[:2],0.,0.,0.,0.,1.]
        def valid(q,p):calls.append(q);return True
        parts,report=blend_corner(a,b,tcp,valid,dict(speed_deg_s=25,acceleration_deg_s2=50),lambda q:None)
        self.assertIsNotNone(parts);self.assertTrue(calls)
        joined=np.vstack(parts)
        np.testing.assert_allclose(joined[0],a[0]);np.testing.assert_allclose(joined[-1],b[-1])
        self.assertLess(len(joined),len(a)+len(b))
        self.assertLessEqual(report['max_line_deviation_m'],.005)
        self.assertLessEqual(report['max_speed_deg_s'],25.)
        self.assertLessEqual(report['max_acceleration_deg_s2'],50.)

    def test_collision_rejection_preserves_original(self):
        a,b=self.paths();before=a.copy()
        parts,report=blend_corner(a,b,lambda q:np.r_[q[:2],0.,0.,0.,0.,1.],
            lambda q,p:False,dict(speed_deg_s=25,acceleration_deg_s2=50),lambda q:None)
        self.assertIsNone(parts);np.testing.assert_array_equal(a,before)


if __name__=='__main__':unittest.main()
