import unittest
from unittest.mock import patch
import importlib.util
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import newton
from scipy.spatial.transform import Rotation
from observed_collision import Collision

spec=importlib.util.spec_from_file_location("place_collision",Path(__file__).resolve().parents[2]/"s20_newton_fullcycle20_20261021"/"collision.py")
place_collision=importlib.util.module_from_spec(spec);spec.loader.exec_module(place_collision)
PlaceCollision=place_collision.Collision


class Array:
    def __init__(self,x):self.x=np.asarray(x)
    def numpy(self):return self.x
    def assign(self,x):self.x=np.array(x,copy=True)


class CollisionAccelerationTests(unittest.TestCase):
    checker_class=Collision

    def setUp(self):
        # Native FK is independent of the geometry broadphase under test.
        self.fk_patch=patch("newton.eval_fk");self.fk_patch.start()
        self.addCleanup(self.fk_patch.stop)

    def evaluate(self,checker,poses):
        if self.checker_class is Collision:
            return checker.validate(np.zeros(6),actual=True,poses=poses)
        checker.world.state.body_q.assign(poses)
        return checker.validate(np.zeros(6),actual=True)

    def world(self):
        model=SimpleNamespace(shape_count=2,body_count=2,
            shape_body=Array([0,1]),shape_flags=Array([2,2]),
            shape_type=Array([int(newton.GeoType.BOX)]*2),
            shape_scale=Array([[.1,.1,.1],[.2,.15,.1]]),
            shape_source=[None,None],shape_label=['robot_box','B1_box'],body_label=['arm','B1'],
            shape_transform=Array([[0,0,0,0,0,0,1]]*2),joint_type=Array([]),
            joint_parent=Array([]),joint_child=Array([]),shape_collision_filter_pairs=[])
        return SimpleNamespace(model=model,arm_count=1,boxes=[1],held=None,
            q=np.zeros(6),qidx=np.arange(6),
            state=SimpleNamespace(body_q=Array([[0,0,0,0,0,0,1]]*2)),
            fk=SimpleNamespace(joint_q=Array(np.zeros(6)),joint_qd=Array(np.zeros(6))))

    def test_rotations_touching_and_pose_invalidation(self):
        w=self.world();slow=self.checker_class(w,accelerated=False);fast=self.checker_class(w)
        for c in (slow,fast):c.arrived={0}
        rng=np.random.default_rng(7)
        for k in range(250):
            pose=np.array([[0.,0,0,0,0,0,1],[0.,0,0,0,0,0,1]])
            pose[1,:3]=rng.uniform(-.5,.5,3)
            pose[1,3:]=Rotation.random(random_state=rng).as_quat()
            if k<4:pose[1]=[.3+[1e-6,0.,-1e-6,.1][k],0,0,0,0,0,1]
            a=self.evaluate(slow,pose);b=self.evaluate(fast,pose)
            self.assertEqual((a,slow.last_hits),(b,fast.last_hits))
        self.assertGreater(fast.stats['aabb_rejected'],0)

    def test_activation_and_held_role_changes(self):
        w=self.world();slow=self.checker_class(w,accelerated=False);fast=self.checker_class(w)
        poses=np.array([[0.,0,0,0,0,0,1],[0.,0,0,0,0,0,1]])
        for active,held in [(False,None),(True,None),(False,1),(False,None)]:
            w.held=held
            for c in (slow,fast):c.arrived={0} if active else set()
            a=self.evaluate(slow,poses)
            b=self.evaluate(fast,poses)
            self.assertEqual((a,slow.last_hits),(b,fast.last_hits))


class PlaceCollisionAccelerationTests(CollisionAccelerationTests):
    checker_class=PlaceCollision


if __name__=='__main__':unittest.main()
