import unittest
from servo_local_speed import tail_scale


class TailSpeedTests(unittest.TestCase):
    def test_no_step_at_tail_boundary(self):
        left=tail_scale(49.99999,1.,66.6666666667,.75,.3)
        right=tail_scale(50.00001,1.,66.6666666667,.75,.3)
        self.assertAlmostEqual(left,right,places=8)

    def test_never_faster_than_old_tail(self):
        for i in range(6701):
            t=i/100
            old=.3 if t>=50. else 1.
            self.assertLessEqual(tail_scale(t,1.,66.6666666667,.75,.3),old+1e-10)

    def test_return_tail_disabled(self):
        for t in (0.,4.,4.99,5.):self.assertEqual(tail_scale(t,1.,5.,1.,.3),1.)


if __name__=='__main__':unittest.main()
