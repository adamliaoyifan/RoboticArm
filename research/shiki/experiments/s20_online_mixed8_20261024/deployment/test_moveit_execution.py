"""Execution artifact contract tests; no SDK construction or motion."""
import unittest
import numpy as np
from compose_cycle import planner_backend,validate_moveit_stream


class MoveItStreamTests(unittest.TestCase):
 def reference(self):
  times=np.linspace(0,4,201);u=times/times[-1]
  q=np.zeros((len(times),6));q[:,0]=5*u**3*(10-15*u+6*u*u)
  return times,q

 def test_slow_resampling_preserves_source_and_rate_caps(self):
  times,q=self.reference();source_times=times[::4];source=q[::4]
  stream=np.column_stack([np.interp(times,source_times,source[:,j]) for j in range(6)])
  result=validate_moveit_stream(source,source_times,stream,12,10)
  self.assertLess(result['source_polyline_max_error_deg'],1e-9)
  self.assertTrue(result['stopped_event_boundaries_checked'])

 def test_duplicate_final_hold_is_accepted(self):
  times,q=self.reference()
  validate_moveit_stream(q,times,np.vstack([q,q[-1]]),12,10)

 def test_changed_geometry_is_rejected(self):
  times,q=self.reference();changed=q.copy();changed[len(q)//2,1]=.01
  with self.assertRaisesRegex(ValueError,'polyline'):
   validate_moveit_stream(q,times,changed,12,10)

 def test_event_boundary_acceleration_is_checked(self):
  times=np.arange(11)*.02;q=np.zeros((11,6));q[:,0]=times
  with self.assertRaisesRegex(ValueError,'rate limits'):
   validate_moveit_stream(q,times,q,12,10)

 def test_downsampled_source_is_rejected(self):
  times,q=self.reference()
  with self.assertRaisesRegex(ValueError,'20 ms'):
   validate_moveit_stream(q,times*.5,q,12,10)

 def test_mixed_backends_are_rejected_and_legacy_custom_is_retained(self):
  self.assertEqual(planner_backend({},{}),'custom')
  self.assertEqual(planner_backend({'planner_backend':'moveit'},{'placement_meta':{'planner_backend':'moveit'}}),'moveit')
  with self.assertRaisesRegex(ValueError,'same planner backend'):
   planner_backend({'planner_backend':'moveit'},{})


if __name__=='__main__':unittest.main()
