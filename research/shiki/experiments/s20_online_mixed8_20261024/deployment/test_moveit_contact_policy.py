import unittest
import numpy as np
from scipy.spatial.transform import Rotation
from types import SimpleNamespace
from moveit_contact_policy import allow_source_ground_contact


class InitialSupportPolicyTests(unittest.TestCase):
 def request(self,**changes):
  data=dict(source_id='B1_collision_box',attached={'index':'source'},stage='PICK_VERTICAL_CLEARANCE',
            initial_support=dict(native_start_validated=True,measured_reference_depth_m=.0046))
  data.update(changes);return data

 def test_only_initial_lift_can_translate_bounded_native_contact(self):
  self.assertTrue(allow_source_ground_contact(self.request()))
  for stage in ['PICK_CONTACT','PICK_TAUGHT_LIFT','B1_HORIZONTAL_INSERT','B1_EMPTY_SEPARATE']:
   with self.subTest(stage=stage):self.assertFalse(allow_source_ground_contact(self.request(stage=stage)))

 def test_missing_or_unvalidated_measurement_is_rejected(self):
  for proof in [None,{},dict(native_start_validated=False,measured_reference_depth_m=.0046),
                dict(native_start_validated=True,measured_reference_depth_m=-.1),
                dict(native_start_validated=True,measured_reference_depth_m=float('nan')),
                dict(native_start_validated=True,measured_reference_depth_m=float('inf'))]:
   with self.subTest(proof=proof):self.assertFalse(allow_source_ground_contact(self.request(initial_support=proof)))

 def test_unattached_source_rule_is_preserved_and_source_is_required(self):
  self.assertTrue(allow_source_ground_contact(self.request(attached=None,initial_support=None)))
  self.assertFalse(allow_source_ground_contact(self.request(source_id=None)))

 def test_original_fcl_still_rejects_deeper_support_penetration(self):
  from observed_collision import Collision
  import newton
  class Array:
   def __init__(self,value):self.value=np.asarray(value)
   def numpy(self):return self.value
  model=SimpleNamespace(shape_count=2,body_count=2,shape_body=Array([-1,0]),
      shape_transform=Array([[0,0,-.01,0,0,0,1],[0,0,0,0,0,0,1]]),
      shape_scale=Array([[2,2,.01],[.27,.175,.115]]),shape_type=Array([int(newton.GeoType.BOX)]*2),
      shape_flags=Array([2,2]),shape_source=[None,None],shape_label=['world_ground','B1_collision_box'],
      body_label=['B1','tcp'],joint_type=Array([]),joint_parent=Array([]),joint_child=Array([]),
      shape_collision_filter_pairs=[])
  world=SimpleNamespace(model=model,arm_count=0,boxes=[0],held=0,tcp=1,
      grip_offset=np.array([0,0,-.115]),grip_rot=Rotation.identity())
  collision=Collision(world);collision.arrived={0};collision.current_source=0
  collision.source_ground_reference_depth_m=.004
  poses=np.array([[0,0,.111,0,0,0,1],[0,0,.226,0,0,0,1]])
  self.assertTrue(collision.validate(np.zeros(6),poses=poses))
  poses[1,2]+=.05
  self.assertTrue(collision.validate(np.zeros(6),poses=poses))
  poses[1,2]=.224
  self.assertFalse(collision.validate(np.zeros(6),poses=poses))
  self.assertEqual(collision.last_hits,[['world_ground','B1_collision_box']])


if __name__=='__main__':unittest.main()
