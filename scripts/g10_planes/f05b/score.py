"""Independently recover the grid from serialized collision geometry."""
import hashlib
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation
from moveit_msgs.msg import PlanningScene
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.convert import message_to_ordereddict
from luggage_planning.placement_prior.snapshot import COLUMN_PREFIX

out = Path(sys.argv[1])
root = Path.home()/'RoboticArm-master/docs/status/evidence/g10-planes-g6'
archive = Path.home()/'RoboticArm-origin-master/docs/status/evidence/orin-g10-2012'
reference = json.loads((root/'height-envelope/scene2/scene.json').read_text())
native = np.fromfile(root/'F00/pass1/native/native.bin', 'u1').reshape(159, 197, 149)
closed = np.fromfile(root/'plan-v2/closed.bin', 'u1').reshape(native.shape).astype(bool)
origin = np.array([-.745, -.985, .53])


def canonical(scene):
    fields = message_to_ordereddict(scene)
    return hashlib.sha256(json.dumps(fields, sort_keys=True, separators=(',', ':'),
                                     allow_nan=False).encode()).hexdigest()


def clear(mask, windows):
    result = np.zeros(len(windows['x']), bool)
    for level in np.unique(windows['z']):
        if level + 21 > len(mask):
            continue
        hit = (mask[level:level+21] | (native[level:level+21] == 3)).any(axis=0)
        prefix = np.pad(hit.astype(int), ((1, 0), (1, 0))).cumsum(0).cumsum(1)
        idx = windows['z'] == level
        x, y, w, h = (windows[k][idx] for k in ('x', 'y', 'w', 'h'))
        result[idx] = (prefix[y+h, x+w]-prefix[y, x+w]-prefix[y+h, x]+prefix[y, x]) == 0
    return result


def check(case, name, expected):
    meta = json.loads((out/f'{case}.json').read_text())
    report = meta['scene']
    assert report['path'] == 'height_envelope' and report['native_boxes'] == 35587
    assert report['added_cells'] == 386805 and report['remaining'] == 381
    assert report['native_sha256'] == hashlib.sha256(closed).hexdigest()
    original = deserialize_message((archive/name/'scene.cdr').read_bytes(), PlanningScene)
    assert canonical(original) == reference['cases'][case]['source_scene']
    scene = deserialize_message((out/f'{case}.cdr').read_bytes(), PlanningScene)
    assert canonical(scene) == report['scene_sha256']
    boxes = [o for o in scene.world.collision_objects if o.id.startswith(COLUMN_PREFIX)]
    scene.world.collision_objects = [o for o in scene.world.collision_objects
                                     if not o.id.startswith(COLUMN_PREFIX)]
    assert scene == original and len(scene.world.collision_objects) == 2
    assert len(boxes) == report['boxes'] == 19619
    assert all(o.header.frame_id == 'world' and len(o.primitives) == len(o.primitive_poses) == 1
               and o.primitives[0].type == o.primitives[0].BOX for o in boxes)
    sizes = np.array([o.primitives[0].dimensions for o in boxes])
    poses = [o.primitive_poses[0] for o in boxes]
    xyz = np.array([[p.position.x, p.position.y, p.position.z] for p in poses])
    quats = np.array([[p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w]
                      for p in poses])
    rotation = Rotation.from_quat(meta['quaternion'])
    centers = rotation.inv().apply(xyz-meta['xyz']) - origin
    low = np.rint((centers-sizes/2)*100).astype(int)
    high = np.rint((centers+sizes/2)*100).astype(int)
    assert (low >= 0).all() and (low < high).all() and (high <= native.shape[::-1]).all()
    raster = np.zeros_like(native, dtype=np.int32)
    for (x, y, z), (X, Y, Z) in zip(low, high):
        raster[z:Z, y:Y, x:X] += 1
    mask = raster > 0
    np.savez_compressed(out/f'{case}.npz', low=low, high=high, closed=closed,
                        added=mask & ~closed, raster=raster)
    lo, hi = low*.01+origin, high*.01+origin
    hi[:, 2] = np.minimum(hi[:, 2], 2.117)
    for observed, target in [(sizes, hi-lo), (xyz, rotation.apply((hi+lo)/2)+meta['xyz']),
                             (np.abs(quats @ meta['quaternion']), 1.), (np.linalg.norm(quats, axis=1), 1.)]:
        np.testing.assert_allclose(observed, target, atol=1e-10, rtol=0)
    assert raster.max() == 1 and not (closed & ~mask).any() and not (mask & (native == 3)).any()
    assert hashlib.sha256(mask).hexdigest() == reference['expected_mask_sha'] == report['blocked_sha256']
    windows = dict(np.load(root/f'priors-r1948/run1/{case}.npz'))
    eligible = ((windows['volume'] == 'free') & (windows['reason'] == 'unknown_above_floor')
                & (windows['z'] > 10))
    before, after = clear(closed, windows), clear(mask, windows)
    lost = eligible & before & ~after
    np.savetxt(out/f'{case}-lost.csv', np.column_stack([np.flatnonzero(lost)] +
               [windows[k][lost] for k in ('x', 'y', 'z', 'w', 'h')]), delimiter=',',
               fmt='%d', header='index,x,y,z,w,h', comments='')
    counts = ((eligible & before).sum(), (eligible & after).sum(), (after & ~before).sum())
    print(case, counts, flush=True)
    assert counts == expected
    y = int(windows['y'][lost][0])
    plt.figure()
    plt.imshow(closed[:, y].astype(int) + 2*(mask & ~closed)[:, y], origin='lower',
               cmap=matplotlib.colors.ListedColormap(['white', '#364252', '#ed974c']))
    plt.title(f'{case} at y={y}   Native (blue), additional closure (orange)')
    plt.xlabel('X cell')
    plt.ylabel('Z cell')
    plt.savefig(out/f'{case}.png')
    plt.close()


check('A', '4a25856c93', (12788, 12629, 0))
check('B', '0dc66dcceb', (13917, 13751, 0))
