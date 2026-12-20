import json
import unittest
from pathlib import Path
from servo_local_speed import stage_window,local_scale


class LocalSpeedTests(unittest.TestCase):
    def setUp(self):
        self.ref=dict(source_stages=['B1_FLIP','B1_HORIZONTAL_INSERT','B1_HORIZONTAL_INSERT','B1_SHIFT'],
                      source_times_s=[0.,10.,15.,20.])
        self.window=stage_window(self.ref,'HORIZONTAL_INSERT',.25,.65)

    def test_exact_window_and_recovery(self):
        self.assertEqual(self.window,(12.5,16.5))
        self.assertEqual(local_scale(14.,1.,self.window,.4,1.),.4)
        self.assertEqual(local_scale(10.,1.,self.window,.4,1.),1.)
        self.assertEqual(local_scale(19.,1.,self.window,.4,1.),1.)
        self.assertAlmostEqual(local_scale(12.,1.,self.window,.4,1.),.7)
        self.assertAlmostEqual(local_scale(17.,1.,self.window,.4,1.),.7)

    def test_never_increases_a_lower_speed_or_changes_return(self):
        self.assertEqual(local_scale(14.,.2,self.window,.4,1.),.2)
        self.assertEqual(local_scale(14.,1.,None,.4,1.),1.)

    def test_invalid_or_legacy_reference_fails_closed(self):
        with self.assertRaises(ValueError):stage_window({},'INSERT',.25,.65)
        with self.assertRaises(ValueError):stage_window(self.ref,'MISSING',.25,.65)
        with self.assertRaises(ValueError):stage_window(self.ref,'HORIZONTAL_INSERT',.8,.2)

    def test_time_stretch_not_geometric_point_edit(self):
        index=0.;last=1200.;tick=0
        slow=[];fast=[]
        while index<last:
            t=index*.02
            scale=local_scale(t,1.,self.window,.4,1.)
            if self.window[0]<=t<=self.window[1]:slow.append(scale)
            if t<11 or t>18:fast.append(scale)
            nxt=min(index+scale,last)
            self.assertGreater(nxt,index)
            index=nxt;tick+=1
        self.assertTrue(slow and fast)
        self.assertTrue(all(s==.4 for s in slow))
        self.assertTrue(all(s==1. for s in fast))
        self.assertGreater(tick,last)


if __name__=='__main__':unittest.main()
