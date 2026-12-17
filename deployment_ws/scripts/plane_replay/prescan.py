"""Offline R1948 OCC decomposition. Does not use the MCAP or start ROS."""
import argparse
from dataclasses import asdict
from datetime import datetime
import hashlib
import json
from pathlib import Path
import platform
import subprocess
import sys
import time

import cv2
import luggage_surface_geometry
import numpy as np

from decompose import contours
from grid_planes import extract_grid, GridSettings
from recording import read_reference, STEP, ORIGIN

HERE = Path(__file__).resolve().parent


def write(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False)+'\n')


def layouts(height, cfg):
    """Reindex the same physical samples. Undo the layout only after segmentation."""
    y, x = np.indices(height.shape)
    for flip in (False, True):
        for turns in range(4):
            def change(field):
                rotated = np.rot90(field, turns)
                return np.ascontiguousarray(np.fliplr(rotated) if flip else rotated)

            inputs = change(height), change(x), change(y)
            start = time.perf_counter_ns()
            maps, patches = extract_grid(*inputs, cfg)
            elapsed_ms = (time.perf_counter_ns()-start) / 1e6
            for key in ('labels', 'core', 'residual_mm'):
                field = maps[key]
                maps[key] = np.rot90(np.fliplr(field) if flip else field, -turns)
            yield maps, patches, dict(turns=turns, flip=flip, extraction_ms=elapsed_ms)


def verify(height, folder, cfg):
    labels = []
    trace = []
    for maps, patches, row in layouts(height, cfg):
        if not labels:
            reference, planes = maps, patches
        labels.append(maps['labels'])
        row.update(changed_cells=int(np.sum(reference['labels'] != maps['labels'])),
                   assigned_missing=int(np.sum(~np.isfinite(height) & (maps['labels'] > 0))),
                   same_core=np.array_equal(reference['core'], maps['core']),
                   same_residual=np.array_equal(reference['residual_mm'], maps['residual_mm'],
                                                equal_nan=True),
                   same_parameters=patches == planes, splits=maps['splits'])
        trace.append(row)
        if (row['changed_cells'] or row['assigned_missing'] or not row['same_core']
                or not row['same_residual'] or not row['same_parameters']):
            np.savez_compressed(folder/'mismatch.npz', height_m=height, **maps)
            np.savez_compressed(folder/'expected.npz', **reference)
            write(folder/'trace.json', trace)
            write(folder/'mismatch.json', [planes, patches])
            raise ValueError('reindexed decomposition mismatch or unobserved cell assigned')
    np.savez_compressed(folder/'maps.npz', height_m=height, layouts=np.stack(labels), **reference)
    write(folder/'trace.json', trace)
    for plane in planes:
        plane['contours'] = contours(reference['labels'] == plane['plane_id'])
    write(folder/'planes.json', planes)
    from plots import overview
    overview(folder, dict(reference, height_m=height), planes, prescan=True)
    return dict(planes=len(planes), assigned_cells=int(np.count_nonzero(reference['labels'])),
                observed_cells=int(np.isfinite(height).sum()), identical_layouts=len(trace),
                median_extraction_ms=float(np.median([r['extraction_ms'] for r in trace])))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--reference', type=Path,
                    default=Path.home()/'robotarm_bags/g10-prescan-20261215-1759')
    ap.add_argument('--out', type=Path, default=HERE.parents[2]/'docs/status/evidence'/
                    datetime.now().strftime('g10-prescan-planes-%Y%m%d-%H%M%S-%f'))
    args = ap.parse_args()
    folder = args.out.resolve()
    folder.mkdir(parents=True, exist_ok=False)
    print('Output', folder, flush=True)
    cv2.setNumThreads(1)
    cfg = GridSettings()

    def git(*args):
        return subprocess.check_output(['git', *args], cwd=HERE, text=True).strip()

    files = [HERE/name for name in ('prescan.py', 'grid_planes.py', 'recording.py',
                                    'decompose.py', 'plots.py', '../plane_replay.sh')]
    package = Path(luggage_surface_geometry.__file__).parent
    geometry_sources = {f.name: hashlib.sha256(f.read_bytes()).hexdigest()
                        for f in sorted(package.glob('*.py'))}
    info = dict(geometry_package=str(package), geometry_sha256=geometry_sources, start=datetime.now().astimezone().isoformat(), head=git('rev-parse', 'HEAD'),
                dirty_entries=len(git('status', '--porcelain').splitlines()), command=sys.argv,
                reference=str(args.reference.resolve()), platform=platform.platform(),
                python=sys.version, numpy=np.__version__, opencv=cv2.__version__,
                settings=asdict(cfg), offline=True,
                script_sha256={f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in files})
    write(folder/'manifest.json', info)
    geom, meta, height = read_reference(args.reference)
    digest = hashlib.sha256((args.reference/'map.checkpoint').read_bytes()).hexdigest()
    if digest != meta['checkpoint_sha256']:
        raise ValueError('checkpoint digest mismatch')
    info.update(checkpoint_sha256=digest, source=meta['identity'], resolution_m=STEP,
                origin_xy_m=ORIGIN.tolist(), floor_z_container_m=geom['floor_z'],
                input='surface.npz height above floor, metres, yx',
                surface_sha256=hashlib.sha256((args.reference/'surface.npz').read_bytes()).hexdigest())
    write(folder/'manifest.json', info)
    result = verify(height, folder, cfg)
    write(folder/'result.json', result)
    info.update(completed=datetime.now().astimezone().isoformat())
    write(folder/'manifest.json', info)
    print(json.dumps(result))


if __name__ == '__main__':
    main()
