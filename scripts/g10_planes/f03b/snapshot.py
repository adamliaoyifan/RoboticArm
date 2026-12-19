"""Restore only the native checkpoint. No ROS nodes or historical surfaces."""
import csv
from dataclasses import asdict
import json
import resource
from pathlib import Path
import subprocess
import sys
import time

import numpy as np
import yaml

from luggage_mapping.observer import ObserverConfiguration, assemble_snapshot
from luggage_mapping.placement_surface import derive_placement_surface


def restore(base, executable):
    identity = yaml.safe_load(subprocess.check_output([executable, base]))
    config = ObserverConfiguration.load(base/'geometry.yaml', base/'observer.yaml')
    assert tuple(identity.pop('xyz')) == config.dimensions_xyz
    meta = json.loads((base/'metadata.json').read_text())
    assert identity == dict(meta['identity'], epoch=2)
    with open('columns.csv') as stream:
        columns = [dict(x=int(r['x']), y=int(r['y']), active_count=int(r['active']),
                        known_count=int(r['known']), has_occupied=bool(int(r['occupied'])),
                        top_z=float(r['top_z'])) for r in csv.DictReader(stream)]
    snapshot = assemble_snapshot(config, identity, 1, columns, Path('native.bin').read_bytes(),
                                 scene_revision=meta['checkpoint_sha256'][:32], request_id='offline-r1948')
    assert snapshot.source.content_sha256 == '1bd44cbdd2697aed57ad5c53554f0633199697236b55eb2300e426b1b2de24cf'
    return snapshot, derive_placement_surface(snapshot, expected_source=snapshot.source)


def main(base, executable, repeats):
    start = time.monotonic()
    snapshot, surface = restore(base, executable)
    planes = [{k: v for k, v in asdict(p).items() if k != 'mask'} for p in surface.planes]
    Path('planes.json').write_text(json.dumps(dict(source=asdict(snapshot.source), planes=planes,
        origin_xy_m=surface.origin_xy_m, resolution_m=surface.resolution_m,
        floor_z_container_m=surface.floor_z_container_m), indent=2))
    np.savez('layer.npz', labels=surface.plane_id, residual=surface.residual_mm,
             state=surface.state.astype(str), z=surface.surface_z_container)
    common = time.monotonic()-start
    samples = []
    if repeats:
        from luggage_mapping.plane_hypothesis import estimate_plane
        for _ in range(repeats):
            before = time.monotonic()
            hypotheses = [estimate_plane(surface, snapshot.volume, i) for i in (1, 3)]
            samples.append(1000*(time.monotonic()-before))
        arrays = {}
        with open('holes.csv', 'w') as stream:
            rows = csv.writer(stream)
            rows.writerow(('plane', 'id', 'x', 'y', 'z_container_m', 'native', 'conflict', 'mask8'))
            for h in hypotheses:
                for key, value in vars(h).items():
                    if isinstance(value, np.ndarray) or key == 'reference_z_m':
                        arrays[f'p{h.plane_id}_{key}'] = value
                for y, x in zip(*np.nonzero(h.hole_id)):
                    rows.writerow((h.plane_id, h.hole_id[y,x], x, y, h.z_container_m[y,x],
                                   h.native_state[y,x], h.conflict[y,x], h.mask8[y,x]))
        np.savez('masks.npz', **arrays)
    Path('metrics.json').write_text(json.dumps(dict(rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss, common_s=common, total_s=time.monotonic()-start,
        samples_ms=samples, p95_ms=float(np.percentile(samples, 95)) if repeats else None)))


if __name__ == '__main__':
    main(Path(sys.argv[1]), sys.argv[2], int(sys.argv[3]))
