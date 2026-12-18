"""Score one historical Newton release, keeping contact and pose failures separate."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from research.newton_scene.drop import FLOOR, RELEASES, release


def analyze(states, contacts, dt, floor, *, shape_count=None):
    n = round(120 / dt)
    t = states['time_s']
    i = contacts['step']
    if (t.shape != (n+1,) or not np.allclose(t, np.arange(n+1)*dt, rtol=0, atol=1e-9)
            or not np.array_equal(i, np.repeat(np.arange(n), states['contact_count']))
            or any(not np.isfinite(v).all() for data in (states, contacts) for v in data.values())):
        raise ValueError('incomplete or invalid samples')
    pose = states['pose'].astype(float)
    rot = Rotation.from_quat(pose[:, 3:])
    velocity = states['velocity'].astype(float)
    inertia = np.array([.148333, .243333, .308333])
    omega = velocity[:, 3:]
    angular = rot.apply(rot.inv().apply(omega) * inertia)
    tilt = np.max(abs(rot.as_euler('xyz', degrees=True)[:, :2]), axis=1)
    height = pose[:, 2]
    drift = np.linalg.norm(pose[:, :2] - pose[round(5/dt), :2], axis=1)
    pairs = contacts['shapes']
    if not (pairs[:, 0] == 0).all() or np.any((pairs[:, 1] <= 0) | (pairs[:, 1] > (shape_count or floor))):
        raise ValueError('expected Newton wrenches on cargo body zero')
    normal = -contacts['normal'].astype(float)
    force = contacts['force_N'].astype(float)
    fn = (force * normal).sum(axis=1)
    friction = np.linalg.norm(force - fn[:, None] * normal, axis=1)
    loaded = fn > 1e-6
    support = pairs[:, 1] == floor
    down = loaded & support & (normal[:, 2] < -.9)
    up = loaded & support & (normal[:, 2] > .9)

    def total(rows):
        result = np.zeros((n, 3))
        np.add.at(result, i, rows)
        return result

    net = total(force)
    steady = t[:-1] >= 8
    net_z = net[steady, 2].mean()
    floor_z = force[support & steady[i], 2].sum()/steady.sum()
    # XPBD accumulates the moment arm over iterations. Report the independent
    # estimate using the initial point as well, without adding it to that torque.
    torque = total(contacts['torque_Nm'])
    initial = total(np.cross(contacts['points_m'][:, 0] - pose[i, :3], force))
    rate = np.diff(angular, axis=0) / dt
    residual = np.linalg.norm(torque - rate, axis=1)
    # Diagnostic only. Compare the same torque against the Euler equation
    # with inertia and gyroscopic term evaluated at the start of the step.
    alpha_local = rot[:-1].inv().apply(np.diff(omega, axis=0) / dt)
    euler = rot[:-1].apply(alpha_local * inertia) + np.cross(omega[:-1], angular[:-1])
    euler_error = np.linalg.norm(torque - euler, axis=1)
    linear = np.linalg.norm(net - [0, 0, 78.4] - 8*np.diff(velocity[:, :3], axis=0)/dt, axis=1)
    stable = t >= 5
    invalid = {
        'tilt': np.flatnonzero(stable & (tilt > 1)),
        'height': np.flatnonzero(stable & ((height < .63) | (height > .70))),
        'drift': np.flatnonzero(stable & (drift > .025)),
        'angular_balance': np.flatnonzero(residual > .001),
        'reverse_support': i[down],
        'frame_load': i[loaded & ~support],
        'no_support': [] if up.any() else [n],
        'weight': [] if abs(net_z - 78.4) <= 1 else [n],
    }
    failures = {name: int(rows[0]) for name, rows in invalid.items() if len(rows)}
    return dict(passed=not failures, first_failure_step=failures, steps=n, contacts=len(i),
                peak_tilt_deg=float(tilt[stable].max()), peak_drift_mm=float(1000*drift[stable].max()),
                height_m=[float(height[stable].min()), float(height[stable].max())],
                mean_total_z_N=float(net_z), mean_floor_z_N=float(floor_z),
                mean_frame_z_N=float(net_z-floor_z), loaded_down=int(down.sum()), loaded_up=int(up.sum()),
                linear_residual_N=float(linear.max()), angular_residual_Nm=float(residual.max()),
                angular_violations=int(len(invalid['angular_balance'])),
                start_inertia_residual_Nm=float(euler_error.max()),
                peak_reverse_N=float(fn[down].max(initial=0.)),
                peak_residual_step=int(np.argmax(residual)),
                settled_residual_Nm=float(residual[t[:-1] >= 8].max()),
                initial_arm_residual_Nm=float(np.linalg.norm(initial-rate, axis=1).max()),
                cone_exceedances=int((friction > .6*fn+1e-6).sum()),
                max_penetration_m=float(contacts['depth_m'].max(initial=0.)))


def verified_inputs(root, kamino_cut=False):
    assembly = 'uld-cut' if kamino_cut else 'uld'
    uld = json.loads((root/assembly/'manifest.json').read_text())
    cargo = json.loads((root/'cargo/manifest.json').read_text())
    if (uld['status'] != 'pass' or uld['cgal']['saved_self_intersections']
            or len(uld['solids']) != 62 or len(cargo['models']) != 25
            or not cargo['capture_complete'] or cargo['dirty_count'] or uld['dirty_count']):
        raise ValueError('missing CAD acceptance')
    cuts = {s['part'] for s in uld['solids'] if 'uncut' in s}
    if cuts != ({24, 27, 28} if kamino_cut else set()):
        raise ValueError('wrong beam geometry')
    files = {}
    for folder, items in [(assembly, uld['solids']), ('cargo', cargo['models'].values())]:
        for item in items:
            path = root/folder/item['file']
            if hashlib.sha256(path.read_bytes()).hexdigest() != item['sha256']:
                raise ValueError(f'changed STL {path}')
            files[path.name] = item['sha256']
    floor, = [item for item in uld['solids'] if item['part'] == 'floor']
    bounds = np.array(FLOOR['center_m']) + np.outer([-.5, .5], FLOOR['size_m'])
    if len(files) != 87 or not np.allclose(bounds, floor['after']['bounds_container'],
                                           atol=1e-7, rtol=0):
        raise ValueError('unexpected inventory or floor')
    return files


def check_manifest(info, files, kamino_cut=False):
    parts = [Path(path).name for path in info['uld']]
    names = [name for name in files if name.startswith('cad_')]
    expected = sorted(names) + (['floor_box.stl'] if kamino_cut else [])
    if (len(names) != 61 or parts != expected
            or Path(info['cargo']).name != 'suitcase_loafbrr_small.stl'
            or any(info['sha256'][path] != files[Path(path).name]
                   for path in [info['cargo'], *info['uld']])):
        raise ValueError('wrong contact assets')
    required = dict(status='complete', capture_complete=True, exit=0, dirty_count=0,
                    frame='container_link', floor_box=FLOOR, mass_kg=8., mu=.6, gap_m=.005,
                    inertia_kg_m2=[.148333, .243333, .308333], solver='XPBD', iterations=24,
                    newton='1.6.1', warp='1.17.0')
    if kamino_cut:
        required.update(solver='Kamino', iterations=None, floor_box=None)
    for key, value in required.items():
        if info[key] != value:
            raise ValueError(f'unexpected {key}')


def score(path, info):
    dt = info['dt']
    if (dt not in (.005, .01) or info['case'] not in RELEASES or info['device'] != 'cuda:0'
            or info['gravity_m_s2'] != -9.8 or info['steps'] != round(120/dt)):
        raise ValueError('expected complete historical drop against the accepted floor')
    with np.load(path/'steps.npz') as states, np.load(path/'contacts.npz') as contacts:
        expected = release(info['case'])
        if (not np.allclose(expected, info['release'], atol=1e-10, rtol=0)
                or not np.allclose(expected, states['pose'][0], atol=1e-6, rtol=0)
                or states['velocity'][0].any() or len(contacts['step']) != info['contacts']):
            raise ValueError('initial conditions or contact count changed')
        count = len(info['uld']) + bool(info['floor_box'])
        floor = info['uld'].index(info['floor_path']) + 1 if 'floor_path' in info else count
        return analyze(dict(states), dict(contacts), dt, floor, shape_count=count)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trace', type=Path)
    parser.add_argument('--assets', type=Path, required=True)
    parser.add_argument('--kamino-cut', action='store_true')
    args = parser.parse_args()
    metadata = json.loads((args.trace/'manifest.json').read_text())
    check_manifest(metadata, verified_inputs(args.assets, args.kamino_cut), args.kamino_cut)
    report = score(args.trace, metadata)
    print(json.dumps(report, allow_nan=False, indent=2))
    raise SystemExit(0 if report['passed'] else 1)
