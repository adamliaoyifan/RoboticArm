"""Read-only, installation-bound checks for a single cargo drop in container_link."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from luggage_description.collision_policy import PENETRATION_TOLERANCE_M
from luggage_newton.assets import CARGO_MESH, FLOOR_MESH, require_release
from luggage_newton.step_trace import iter_steps
from research.newton_scene.pickup_support import mesh_vertices
from simulation_receipt import valid_receipt, verify_seal


def floor_geometry(hello):
    def vertices(relative):
        path, = (Path(p) for p in hello['loaded'] if p.endswith('/' + relative))
        return mesh_vertices(path, hello['loaded'][str(path)])

    return vertices(CARGO_MESH), vertices(FLOOR_MESH)


def floor_gaps(states, geometry):
    values = np.asarray(states, dtype=float)
    if (values.ndim != 2 or values.shape[1] != 13
            or not np.isfinite(values).all()
            or np.any(abs(np.linalg.norm(values[:, 3:7], axis=1) - 1) > 1e-5)):
        raise ValueError('INVALID_CARGO_SEQUENCE')
    points, deck = geometry
    rotation = Rotation.from_quat(values[:, 3:7])
    axes = rotation.as_matrix()
    # Bound temporary storage even for the first box of a long multi-box run.
    bottom = np.concatenate([(axes[i:i+256, 2] @ points.T).min(axis=1)
                             for i in range(0, len(values), 256)])
    gaps = values[:, 2] - deck[:, 2].max() + bottom
    if gaps.min() < -PENETRATION_TOLERANCE_M:
        raise ValueError(f'FLOOR_PENETRATION at sample {gaps.argmin()} gap={gaps.min()}')
    return gaps


def settlement(states, floor_contacts, geometry, tail, *, support_contacts=None):
    """Check all sampled floor gaps, then measure stability across the final window."""
    if len(states) != len(floor_contacts) or len(states) < tail or tail < 2:
        raise ValueError('INVALID_CARGO_SEQUENCE')
    gaps = floor_gaps(states, geometry)
    values = np.asarray(states, dtype=float)
    points, deck = geometry
    rotation = Rotation.from_quat(values[-tail:, 3:7])
    axes = rotation.as_matrix()
    for i in (0, 1):
        horizontal = axes[-tail:, i] @ points.T + values[-tail:, i, None]
        if horizontal.min() < deck[:, i].min() or horizontal.max() > deck[:, i].max():
            raise ValueError('OUTSIDE_FLOOR')
    if support_contacts is not None:
        if len(support_contacts) != len(states) or any(
                type(c) is not int or c <= 0 for c in support_contacts[-tail:]):
            raise ValueError('NO_LOAD_BEARING_SUPPORT')
    elif any(type(c) is not int or c <= 0 for c in floor_contacts[-tail:]):
        raise ValueError('NO_FLOOR_SUPPORT')
    linear = np.linalg.norm(values[-tail:, 7:10], axis=1).max()
    angular = np.linalg.norm(values[-tail:, 10:], axis=1).max()
    tilt = np.abs(rotation[-tail:].as_euler('xyz', degrees=True)[:, :2]).max()
    if linear > .02 or angular > .05 or tilt > 1.:
        raise ValueError('CARGO_NOT_SETTLED')
    return dict(samples=len(values), tail_samples=tail, minimum_gap_m=float(gaps.min()),
                final_gap_m=float(gaps[-1]), tail_linear_m_s=float(linear),
                tail_angular_rad_s=float(angular), tilt_deg=float(tilt),
                minimum_floor_contacts=min(floor_contacts[-tail:]))


def check(root):
    manifest, hello, verdict = (json.loads((root / name).read_bytes())
                                for name in ('manifest.json', 'hello.json', 'acceptance.json'))
    pin = verify_seal(root, manifest, verdict['seal_sha256'])
    if (not valid_receipt(verdict, manifest, pin, 0) or verdict['mode'] != 'diagnostic'
            or manifest['outcome'] != 'CLOCK_ONLY_COMPLETE' or manifest['engine'] != hello['solver']
            or hello['solver'] not in ('mujoco', 'isaaclab') or manifest['box_count'] != 1):
        raise ValueError('INVALID_DROP_RUN')
    cargo, = (Path(p) for p in hello['loaded'] if p.endswith('/' + CARGO_MESH))
    require_release(cargo.parents[2], manifest['newton_assets_sha256'])
    rows = list(iter_steps(root))
    dt = hello['dt_ns']
    if (len(rows) != manifest['steps'] or len(rows) * dt < 1_000_000_000
            or any(r['seq'] != i or r['sim_ns'] != i * dt or r['epoch'] != hello['epoch']
                   for i, r in enumerate(rows, 1))):
        raise ValueError('INVALID_DROP_CLOCK')
    fall = hello['initial'][2] - rows[-1]['pose'][2]
    if fall <= 0 or rows[0]['contacts'] or not any(r['twist'][2] < 0 for r in rows):
        raise ValueError('NO_FREE_FALL')
    stable = settlement([r['pose'] + r['twist'] for r in rows],
                        [r['floor_contacts'][0] for r in rows], floor_geometry(hello),
                        1 + 500_000_000 // dt)
    return dict(run_id=manifest['run_id'], engine=hello['solver'], fall_m=fall, **stable)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('world', type=Path)
    print(json.dumps(check(parser.parse_args().world), indent=2, allow_nan=False))
