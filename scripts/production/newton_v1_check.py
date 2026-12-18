import json
from hashlib import sha256

import numpy as np
from scipy.spatial.transform import Rotation

from luggage_description.operation_defaults import FrozenOperation
from luggage_newton.inputs import checked, fixture
from luggage_newton.reference import read_step
from luggage_newton.session import Session

POSE_WINDOW_START_S = 5
LOAD_WINDOW_START_S = 8


def verify_inset(geometry, placement, expected):
    hull = geometry['hull']
    gaps = [side * (hull[key][i] - placement[key][i])
            for key, side in [('lower', -1), ('upper', 1)] for i in (0, 1)]
    if not (np.isfinite(expected) and expected >= 0
            and geometry.get('eval_placement_inset_m', 0.) == expected
            and all(g >= geometry['hull_margin_m'] + expected - 1e-9 for g in gaps)):
        raise ValueError('NEWTON_PLACEMENT_INSET')
    if abs(placement['lower'][2] - hull['lower'][2]) > 1e-9:
        raise ValueError('NEWTON_FLOOR_REQUIRED')
    return min(gaps)


def verify_settling(poses, forces, dt):
    start = round(POSE_WINDOW_START_S / dt)
    steady = round(LOAD_WINDOW_START_S / dt)
    if len(poses) <= steady or len(poses) != len(forces):
        raise ValueError('NEWTON_SHORT_SETTLING_TRACE')
    stable = np.asarray(poses[start:])
    tilt = np.abs(Rotation.from_quat(stable[:, 3:]).as_euler('xyz', degrees=True)[:, :2]).max()
    drift = np.linalg.norm(stable[:, :2] - stable[0, :2], axis=1).max()
    load = np.mean(forces[steady:])
    if not (tilt <= 1 and drift <= .025 and stable[:, 2].min() >= .63
            and stable[:, 2].max() <= .70 and abs(load - 78.4) <= 1):
        raise ValueError('NEWTON_UNSTABLE_RELEASE')
    return dict(post_release_s=len(poses)*dt, peak_tilt_deg=float(tilt),
                peak_drift_m=float(drift), floor_load_n=float(load), final_center_m=poses[-1][:3])


def verify_physics(root, manifest, hello, spec, floor):
    attach, release = map(json.loads, (root/'vacuum.jsonl').read_text().splitlines())
    session = Session(hello['world'], hello['epoch'], hello['dt_ns'])
    poses, loads, gaps = [], [], []
    seq = 0
    with (root/'contacts.bin').open('rb') as contacts, (root/'steps.jsonl').open() as steps:
        for seq, line in enumerate(steps, 1):
            row = json.loads(line)
            session.check(row, 'state', seq)
            raw = read_step(contacts, row, len(spec['uld']) + 1, spec['contact_max'])
            phase = 'PICKUP' if seq <= attach['seq'] else 'HELD' if seq <= release['seq'] else 'RELEASED'
            if row['phase'] != phase or row['arrival'] != hello['arrival']:
                raise ValueError('NEWTON_PHASE')
            if phase == 'HELD':
                gaps.append(row['payload_clearance']['gap_m'])
            elif phase == 'RELEASED':
                poses.append(row['pose'])
                loads.append(float(raw[raw[:, 1] == floor, 15].sum()))
        if contacts.read(1) or seq != manifest['steps'] or not gaps or not all(g > 0 for g in gaps):
            raise ValueError('NEWTON_PHYSICS_TRACE')
    return dict(held_steps=len(gaps), min_payload_gap_m=min(gaps),
                **verify_settling(poses, loads, hello['dt_ns'] / 1e9))


def verify_evaluation(root, assets, manifest, launch, request):
    from luggage_newton.contact_surface import _mesh

    from luggage_newton.assets import require_release
    require_release(assets, manifest['newton_assets_sha256'])
    config = FrozenOperation.restore(json.loads((root/'operation_profile.json').read_bytes()),
                                     manifest['operation_config_sha256'])
    if dict(config) != launch['resolved'] or config.digest != launch['operation_config_sha256']:
        raise ValueError('NEWTON_EVAL_PROFILE')
    hello = json.loads((root/'hello.json').read_bytes())
    spec = checked(root/'platform.json', hello['platform_sha256'])
    info, _ = fixture(assets, manifest['dt_ms'])
    cargo = info['cargo']
    if hello['loaded'][cargo] != info['sha256'][cargo] or spec['uld'][:-1] != info['uld']:
        raise ValueError('NEWTON_EVAL_ASSETS')
    size = np.ptp(_mesh(cargo, info['sha256'][cargo]), axis=0).tolist()
    folder = root/'operation/prepare/cpp'/sha256(request.request_id.encode()).hexdigest()
    data = json.loads((folder/'input.json').read_bytes())
    placement = json.loads((folder/'result.json').read_bytes())['selected']['placement']
    box, = data['boxes']
    observed = request.detection
    if (box['id'] != hello['arrival']['model_name'] or box['dimensions_wdh'] != size
            or [observed.width, observed.depth, observed.height] != size):
        raise ValueError('NEWTON_MESH_SIZE')
    inset = float(config['eval_placement_inset_m'])
    clearance = verify_inset(data['geometry'], placement, inset)
    floor = info['uld'].index(info['floor_path']) + 1
    return dict(eval_placement_inset_m=inset, nominal_wall_gap_m=clearance, mesh_size_m=size,
                physics=verify_physics(root, manifest, hello, spec, floor))
