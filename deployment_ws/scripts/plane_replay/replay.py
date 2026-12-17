"""Offline G10 prototype. Does not create ROS nodes, publishers or subscriptions."""
import argparse
from dataclasses import asdict
from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import platform
import subprocess
import sys
import time

import cv2
import luggage_surface_geometry
import numpy as np
import yaml
from analysis import replay, confirm
from decompose import Settings
from recording import read_bag, read_reference, ORIGIN, STEP
from view import render

HERE = Path(__file__).resolve().parent
BAGS = Path.home() / 'robotarm_bags'


def write(path, item):
    path.write_text(json.dumps(item, ensure_ascii=False, indent=2, allow_nan=False)+'\n')


def main():
    start = time.perf_counter()
    cv2.setNumThreads(1)
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--bag', type=Path, default=BAGS/'all_topics_20261215_175024')
    ap.add_argument('--reference', type=Path, default=BAGS/'g10-prescan-20261215-1759')
    ap.add_argument('--out', type=Path, default=HERE.parents[2]/'docs/status/evidence'/
                    datetime.now().strftime('g10-planes-%Y%m%d-%H%M%S-%f'))
    ap.add_argument('--verify', action='store_true', help='run subset checks and synthetic controls')
    args = ap.parse_args()
    folder = args.out.resolve()
    folder.mkdir(parents=True, exist_ok=False)
    print('Output', folder, flush=True)
    def git(*args):
        return subprocess.check_output(['git', *args], cwd=HERE, text=True).strip()
    source = [f for f in HERE.iterdir() if f.suffix in ('.py','.cpp','.sh')]+[HERE.parent/'plane_replay.sh']
    package = Path(luggage_surface_geometry.__file__).parent
    geometry_sources = {f.name: hashlib.sha256(f.read_bytes()).hexdigest()
                        for f in sorted(package.glob('*.py'))}
    info = dict(geometry_package=str(package), geometry_sha256=geometry_sources, start=datetime.now().astimezone().isoformat(), head=git('rev-parse','HEAD'),
                dirty_tracked=len(git('status','--porcelain','-uno').splitlines()),
                command=sys.argv, platform=platform.platform(), python=sys.version,
                numpy=np.__version__, opencv=cv2.__version__, load=os.getloadavg(),
                settings=asdict(Settings()), script_sha256={
                    f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in source},
                input_metadata_sha256=hashlib.sha256((args.bag/'metadata.yaml').read_bytes()).hexdigest(),
                offline=True)
    write(folder/'manifest.json', info)
    read_bag(args.bag, args.reference, folder)
    geom, meta, reference = read_reference(args.reference)
    config = yaml.safe_load((args.reference/'observer.yaml').read_text())
    limit = config['cargo_support_z_max_m'] - geom['floor_z']
    with np.load(folder/'frames.npz') as archive:
        data = dict(archive)
    maps, patches, result, checkpoints, updates = replay(data, limit, range(len(data['stamps'])), True)
    np.savetxt(folder/'updates.csv', updates, fmt=['%d','%d','%.6f'], delimiter=',',
               header='frame,returns,update_ms', comments='')
    np.savez_compressed(folder/'maps.npz', **maps, reference_m=reference)
    write(folder/'planes.json', patches)
    write(folder/'progress.json', checkpoints)
    result.update(resolution_m=STEP, origin_xy_m=ORIGIN.tolist(), cargo_limit_above_floor_m=limit,
                  coordinate_frame='container_link XY, Z relative to floor',
                  reference_revision=meta['identity']['map_revision'], reference_only=True)
    write(folder/'result.json', result)
    if not patches:
        raise ValueError('no measured patches, inspect trace.jsonl and maps.npz')
    render(folder)
    info['through_html_s'] = time.perf_counter()-start
    from plots import overview, consistency
    overview(folder, maps, patches)
    info['through_overview_s'] = time.perf_counter()-start
    if args.verify:
        from controls import run
        checks = confirm(data, limit, folder, maps)
        if 'first_second_roi' in checks and 'even_odd_roi' in checks:
            consistency(folder, checks)
        run(folder/'controls')
    info.update(completed=datetime.now().astimezone().isoformat(), duration_s=time.perf_counter()-start)
    write(folder/'manifest.json', info)
    print('Planes', len(patches), 'Assigned', result['assigned'], 'ROI', result['roi'])
    print('Viewer', (folder/'index.html').as_uri())


if __name__ == '__main__':
    main()
