"""Bounded non-scored replay: native sensor frames -> installed O core."""
import argparse
import hashlib
import importlib.util
import json
from pathlib import Path
import shutil
import subprocess
import time

import numpy as np

ROOT = Path(__file__).resolve().parent
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--output', required=True, type=Path)
OUT = parser.parse_args().output.resolve()
PREFIX = Path('/home/adamliao/.cache/elfin-capacity-provenance-20261126/install-production/uld_occ_observer')
MAP = ROOT.parents[1] / 'evaluation/first_box_diagnostic/runtime/map_owner/5918f8905a3bb8e6c981a0cce87cb4b26f02c0bc2c2d8997bf3facfb5718b67c'
spec = importlib.util.spec_from_file_location('geometry', ROOT/'measure_projection_control.py')
geometry = importlib.util.module_from_spec(spec)
spec.loader.exec_module(geometry)


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def write(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False)+'\n')


def command(argv, folder, timeout):
    write(folder/'command.json', argv)
    started = time.monotonic()
    with (folder/'stdout.log').open('wb') as stdout, (folder/'stderr.log').open('wb') as stderr:
        result = subprocess.run(argv, stdout=stdout, stderr=stderr, timeout=timeout)
    write(folder/'result.json', dict(returncode=result.returncode, elapsed_s=time.monotonic()-started))
    if result.returncode:
        raise RuntimeError(f'{folder.name}: exit {result.returncode}')


def main():
    # Qualify finite truth before opening any captured cloud.
    assert np.allclose(geometry.plane(np.array([0., 0., 1.]),
        np.array([[0., 0., -1.], [0., 0., 1.], [2., 0., -1.]]), 0., np.ones(2)),
        [1., np.inf, np.inf])
    assert np.allclose(geometry.box(np.array([0., 0., 2.]),
        np.array([[0., 0., -1.], [0., 0., 1.]]), np.array([-.5]*3), np.array([.5]*3)), [1.5, np.inf])
    build = OUT/'build'
    build.mkdir()  # Never overwrite a failed attempt.
    inputs = [ROOT/'owner_replay.cpp', Path(__file__), OUT/'PLAN.md', MAP/'geometry.yaml', MAP/'observer.yaml']
    inputs += list((PREFIX/'include').rglob('*.hpp'))
    inputs += [PREFIX/'lib/libuld_occ_observer_core.so', PREFIX/'lib/libuld_occ_observer_io.so']
    write(OUT/'input_identity.json', {str(p): digest(p) for p in inputs})
    for name in ('geometry.yaml', 'observer.yaml'):
        shutil.copy2(MAP/name, OUT/name)
    executable = build/'replay'
    command(['g++', '-std=c++17', '-O2', str(ROOT/'owner_replay.cpp'),
        '-I'+str(PREFIX/'include'), '-L'+str(PREFIX/'lib'),
        '-Wl,-rpath,'+str(PREFIX/'lib'), '-luld_occ_observer_io',
        '-luld_occ_observer_core', '-lyaml-cpp', '-loctomap', '-loctomath',
        '-o', str(executable)], build, 120)
    (build/'ldd.txt').write_text(subprocess.check_output(['ldd', str(executable)], text=True))
    write(build/'executable.json', dict(sha256=digest(executable)))
    summary = []
    for case in ('plane', 'raised', 'old_plane', 'old_raised', 'aligned_raised'):
        reference = ROOT/'projection_ab01'/('interpolated_'+case)
        pose, rotation, floor, truth, valid, interior, h, v = geometry.scene(reference)
        directions = np.stack([np.cos(v)*np.cos(h), np.cos(v)*np.sin(h), np.sin(v)], axis=-1)
        with np.errstate(invalid='ignore'):
            ideal = directions*truth[..., None]
        ideal[~valid] = np.nan
        for mode in ('analytic', 'nearest', 'interpolated'):
            folder = OUT/(mode+'_'+case)
            folder.mkdir()
            native = ROOT/'projection_ab01'/((mode if mode != 'analytic' else 'interpolated')+'_'+case)
            frames = [(ideal, valid)]*3 if mode == 'analytic' else geometry.frames(native)
            assert len(frames) == 3
            paths = []
            for i, (xyz, _) in enumerate(frames, 1):
                path = folder/f'frame{i}.bin'
                np.asarray(xyz, dtype='<f8').tofile(path)
                paths.append(str(path))
            dto = dict(rotation=rotation.flatten().tolist(), translation=pose[:3].tolist(), frames=paths)
            write(folder/'input.json', dto)
            sources = [native/'world.sdf', native/'manifest.json']
            sources += [native/row['path'] for row in json.loads((native/'manifest.json').read_text())['frame_files']]
            write(folder/'identity.json', {str(p):digest(p) for p in sources+[Path(p) for p in paths]})
            command([str(executable), str(OUT/'geometry.yaml'), str(OUT/'observer.yaml'),
                str(folder/'input.json'), str(folder/'snapshots.jsonl')], folder, 120)
            for line in (folder/'snapshots.jsonl').read_text().splitlines():
                snapshot = json.loads(line)
                cells = snapshot['cells']
                occupied = [c[:3] for c in cells if c[3] == 2]
                active = sum(c[2] for c in snapshot['surface'])
                row = dict(case=case, mode=mode, frame=snapshot['frame'],
                    status=snapshot['status'], observed_revision=snapshot['observed_revision'],
                    occupied=len(occupied), occupied_keys=occupied,
                    known_free=sum(c[3] == 1 for c in cells), unknown=active-len(cells),
                    bottom_occupied=sum(c[2] == 0 for c in occupied),
                    bottom_endpoint_count=len(snapshot['bottom_endpoints']),
                    source_interior_samples=int(interior.sum()), elapsed_s=snapshot['elapsed_s'])
                summary.append(row)
            write(OUT/'progress.json', summary)
    write(OUT/'measurements.json', summary)
    identities = json.loads((OUT/'input_identity.json').read_text())
    assert all(digest(p) == value for p, value in identities.items())
    write(OUT/'completion.json', dict(owners=15, integrations=len(summary), inputs_unchanged=True,
        scored_units=0, readiness='not_evaluated', admission='not_evaluated', product='not_evaluated'))
    print(json.dumps([r for r in summary if r['frame'] == 3]))


if __name__ == '__main__':
    main()
