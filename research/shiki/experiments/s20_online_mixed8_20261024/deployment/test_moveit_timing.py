import sys,unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
from straight_place.moveit_timing import bounded_timed_reference,effective_pick_policy
from straight_place.joint_quality import assess
class TimedReferenceTests(unittest.TestCase):
 def test_valid_time_law_is_not_warped_again(self):
  u=np.linspace(0,1,201);q=np.zeros((201,6));q[:,0]=.2*u**3*(10-15*u+6*u*u)
  result=bounded_timed_reference(q,4.,dict(speed_deg_s=25,acceleration_deg_s2=50))
  np.testing.assert_allclose(result,q,atol=1e-12)
 def test_stretch_obeys_stopped_endpoint_rate_limits_and_keeps_geometry(self):
  u=np.linspace(0,1,51);q=np.zeros((51,6));q[:,0]=1.2*u**3*(10-15*u+6*u*u);q[:,1]=.5*q[:,0]-.1
  result=bounded_timed_reference(q,1.,dict(speed_deg_s=25,acceleration_deg_s2=50))
  values=assess(result,[-6]*6,[6]*6)
  self.assertLessEqual(max(values['max_speed_deg_s']),25.0001)
  self.assertLessEqual(max(values['max_acceleration_deg_s2']),50.0001)
  np.testing.assert_allclose(result[:,1],.5*result[:,0]-.1,atol=1e-12)
  np.testing.assert_allclose(result[[0,-1]],q[[0,-1]])
 def test_phase_caps_remain_stricter_than_general_policy(self):
  config=dict(baseline=dict(selected_usable_joint_max_velocity_deg_s=[120]*6,selected_usable_joint_max_acceleration_deg_s2=[100]*6),phase_velocity_fractions=dict(approach=.2),executor_max_velocity_deg_s=60,executor_limit_fraction=.2,reference_acceleration_cap_deg_s2=[10]*6)
  policy=effective_pick_policy(dict(speed_deg_s=25,acceleration_deg_s2=50),config,'approach')
  self.assertEqual(policy['speed_deg_s'],12);self.assertEqual(policy['acceleration_deg_s2'],10)
 def test_nonfinite_input_is_rejected(self):
  with self.assertRaises(ValueError):bounded_timed_reference(np.full((2,6),np.nan),1.,{})
if __name__=='__main__':unittest.main()
