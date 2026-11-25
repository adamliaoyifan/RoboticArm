#!/usr/bin/env python3
"""Pre-flight validation of audit.py helpers on SYNTHETIC data only.

Touches no evidence file; imports audit.py (main() is guarded). Every check
prints PASS/FAIL; a non-zero exit means the audit must not be launched.
"""
import importlib.util
import sys
import numpy as np
from scipy.spatial.transform import Rotation

spec = importlib.util.spec_from_file_location(
    'audit', '/home/adamliao/work/elfin_humble_ws/docs/status/evidence/'
             'g12_atlas_native_timing/20261124/claude_review/audit.py')
audit = importlib.util.module_from_spec(spec)
spec.loader.exec_module(audit)

results = []


def check(name, cond):
    results.append((name, bool(cond)))
    print(('PASS ' if cond else 'FAIL ') + name)


# --- pose_close: .magnitude() now a method call, returns float ---
p = (1., 2., 3., 0., 0., 0., 1.)
check('pose_close identical', audit.pose_close(p, p, 1e-12))
q = (1., 2., 3.000001, 0., 0., 0., 1.)
check('pose_close detects 1um shift at tol 1e-12', not audit.pose_close(p, q, 1e-12))
check('pose_close accepts 1um shift at tol 1e-5', audit.pose_close(p, q, 1e-5))
qrot = (1., 2., 3.) + tuple(Rotation.from_euler('z', 0.01).as_quat())
check('pose_close detects 0.01rad at tol 1e-12', not audit.pose_close(p, qrot, 1e-12))

# --- my_sat_overlap: touching counts as overlap (engineering semantics) ---
z, R, h = np.zeros(3), np.eye(3), np.ones(3)
check('SAT: coincident unit boxes overlap', audit.my_sat_overlap(z, R, h, z, R, h))
check('SAT: d=3 separated (gap)', not audit.my_sat_overlap(np.array([3., 0., 0.]), R, h, z, R, h))
check('SAT: d=2 touching face = overlap', audit.my_sat_overlap(np.array([2., 0., 0.]), R, h, z, R, h))
check('SAT: d=2 shrunk 1um = separated',
      not audit.my_sat_overlap(np.array([2., 0., 0.]), R, h - 1e-6, z, R, h - 1e-6))
r45 = Rotation.from_euler('z', np.pi / 4).as_matrix()
check('SAT: rotated 45deg at d=1.9 overlaps',
      audit.my_sat_overlap(np.array([1.9, 0., 0.]), r45, h, z, R, h))
check('SAT: y-offset separated', not audit.my_sat_overlap(z, R, h, np.array([0., 5., 0.]), R, h))

# --- compose7 round trip ---
a7 = (1., 2., 3., 0., 0., 0., 1.)
b7 = (0.5, 0., 0.) + tuple(Rotation.from_euler('z', np.pi / 4).as_quat())
ctr, quat = audit.compose7(a7, b7)
check('compose7 translation', np.allclose(ctr, (1.5, 2., 3.), atol=1e-9))
check('compose7 identity chain', np.allclose(
    audit.compose7(a7, audit.IDENT7)[0], a7[:3], atol=0))

# --- box_of on a synthetic CollisionObject (array-safe paths) ---
from shape_msgs.msg import SolidPrimitive
from moveit_msgs.msg import CollisionObject
from geometry_msgs.msg import Pose


def mkpose(x, y, z, q=(0., 0., 0., 1.)):
    s = Pose(); s.position.x, s.position.y, s.position.z = x, y, z
    s.orientation.x, s.orientation.y, s.orientation.z, s.orientation.w = q
    return s


obj = CollisionObject()
obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[2., 2., 2.])]
obj.primitive_poses = [mkpose(0., 0., 0.)]
obj.pose = mkpose(0., 0., 0.)
c, Rm, hh = audit.box_of(obj, audit.IDENT7)
check('box_of unit-aligned box centre', np.allclose(c, 0))
check('box_of half-extents', np.allclose(hh, 1.))
check('box_of rotation identity', np.allclose(Rm, np.eye(3)))
obj.pose = mkpose(5., 0., 0.)
c2, _, _ = audit.box_of(obj, audit.IDENT7)
check('box_of honours object pose offset', np.allclose(c2, (5., 0., 0.)))
c3, _, _ = audit.box_of(obj, (10., 0., 0., 0., 0., 0., 1.))
check('box_of composes parent transform', np.allclose(c3, (15., 0., 0.)))
# numpy-array fields inside differs() pattern: float64[6] array equality
arr_a = np.array([0.1, 0.2, 0.3, 0.4, 0.5, 0.6])
arr_b = arr_a.copy()


def differs_vals(a, b):
    try:
        return not (a == b)
    except ValueError:
        return not bool((np.asarray(a) == np.asarray(b)).all())


check('array-safe compare equal float64[6]', not differs_vals(arr_a, arr_b))
arr_b[3] += 1e-9
check('array-safe compare detects 1e-9 change', differs_vals(arr_a, arr_b))
check('seed allclose atol semantics', np.allclose((0.1, 0.2), (0.1 + 5e-13, 0.2), rtol=0., atol=1e-12))

# --- json serializability of typical rows ---
import json
row = dict(complete=True, success=False, reason='NO_VALID_IK', checked_states=12,
           elapsed_s=0.081, timings_s={'scene_build': 0.02, 'solve': 0.05},
           terminal_stage='solve', budget_s=0.2, target_hash='ab' * 8, seed_hash='cd' * 8)
check('json.dumps sample pair row', isinstance(json.dumps(row), str))

fails = [n for n, ok in results if not ok]
print('\n%d checks, %d failed' % (len(results), len(fails)))
sys.exit(1 if fails else 0)
