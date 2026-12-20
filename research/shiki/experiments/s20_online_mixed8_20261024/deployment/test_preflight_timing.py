import unittest
from preflight_timing import main_accounting,phase_accounting,partition,place_accounting


class TimingAccountingTests(unittest.TestCase):
    def test_children_and_residual_sum_to_parent_not_nested_double_count(self):
        phase=phase_accounting('pick',dict(runtime_initialization_s=2.,wall_s=5.),6.)
        report=dict(grasp_preparation_s=1.,attempts=[dict(pick=dict(wall_s=6.,timing_s=phase))])
        value=main_accounting(report,10.)
        self.assertAlmostEqual(sum(p['seconds'] for p in value['parts']),10.)
        self.assertAlmostEqual(sum(p['percent'] for p in value['parts']),100.)
        values={p['name']:p['seconds'] for p in value['parts']}
        self.assertEqual(values['pick_initialization'],2.)
        self.assertEqual(values['pick_compute'],3.)
        self.assertEqual(values['imports_exports'],1.)
        self.assertEqual(values['startup_dispatch_other'],3.)

    def test_failed_attempts_are_counted(self):
        result=dict(initialization_s=1.,compute_s=2.)
        phase=phase_accounting('place',result,4.)
        report=dict(attempts=[dict(place=dict(timing_s=phase)),dict(place=dict(timing_s=phase))])
        value=main_accounting(report,10.)
        values={p['name']:p['seconds'] for p in value['parts']}
        self.assertEqual(values['place_compute'],4.)
        self.assertEqual(values['place_initialization'],2.)

    def test_material_overlap_is_rejected(self):
        with self.assertRaises(ValueError):partition(1.,dict(a=.8,b=.8))

    def test_two_place_views_have_independent_denominators(self):
        value=place_accounting(dict(compute_s=10.,placement_meta=dict(
            optimizer=dict(ik_s=2.,cad_s=3.),stage_timing_s=dict(outside_flip=4.,empty_return=2.))))
        for view in ['algorithm','actions']:
            self.assertEqual(value[view]['total_s'],10.)
            self.assertAlmostEqual(sum(p['percent'] for p in value[view]['parts']),100.)


if __name__=='__main__':unittest.main()
