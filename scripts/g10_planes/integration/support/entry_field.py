"""R1948 held entry survey. No synthetic plate, substitute TF or motion service."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict
import gzip
from hashlib import sha256
import json
import os
from pathlib import Path
from time import monotonic_ns

from g10_planes.f03b.snapshot import restore
from g10_planes.elevation.entry_layers import propose_layers
from g10_planes.elevation.support.entry_contact import evaluate_entry_contact
from luggage_description.placement_rotation import PlacementRotation, placement_rotation
from luggage_planning.placement_prior.contracts import Transform

from .entry_export import field_robot, CONTENT, CHECKPOINT, MODEL, SCENE
from .held_scene import known_geometry
from .r1948 import _save_grid
from .selection import ReleaseScreen, select
from .workload import AUTO, CASES_SHA256, DIRECTIONS, sizes


def _contact(snapshot, layers, xyz, rotation, wdh):
    extent = rotation.extents(wdh)
    proof = evaluate_entry_contact(snapshot, layers, center_xy_container=xyz[:2],
        footprint=extent[:2], bottom_z_container=xyz[2]-extent[2]/2, size_wdh=wdh)
    return {k:proof[k] for k in ('source_digest','source_kind','field_status','verdict','missing',
                                'requested_bottom_z_container','execution_permit')}


def _case(snapshot, name):
    model, world = field_robot(_source() / 'scene.yaml')
    layers = propose_layers(snapshot)
    wdh = sizes()[name]
    geometry = known_geometry(wdh)
    attachment = Transform(geometry.t_tool_box_translation, geometry.t_tool_box_quaternion_xyzw)
    directory = Path(name)
    directory.mkdir()
    with (directory/'requests.jsonl').open('x') as stream:
        for pose, yaw in (*DIRECTIONS, AUTO):
            grid = directory/f'{pose}-{yaw}.csv.gz'
            trace = directory/f'{pose}-{yaw}.json.gz'
            screen = ReleaseScreen(model, world, attachment)
            diagnostics = {}
            start = monotonic_ns()
            targets = select(snapshot, wdh, pose_id=pose, yaw_deg=yaw, screen=screen,
                             geometry=geometry, diagnostics=diagnostics,
                             on_candidates=lambda rows: _save_grid(grid, rows))
            search_ns = monotonic_ns()-start
            stats, = screen.records
            with gzip.open(trace, 'xt', compresslevel=2) as file:
                json.dump(stats, file, allow_nan=False, separators=(',',':'))
            # Any future positive must be recorded, even when first seen on this
            # same grid. A geometric target cannot provide its own load evidence.
            proofs = [_contact(snapshot, layers, t.translation, placement_rotation(t.quaternion_xyzw), wdh)
                      for t in targets]
            example = None
            best = diagnostics['best_rejected']
            if best:
                rot = PlacementRotation(best['heading_rad'], pose in ('WHD','HWD'))
                example = _contact(snapshot, layers, best['center_container'], rot, wdh)
            row = dict(case_id=name, wdh=wdh, pose_id=pose, yaw_deg=yaw, grid=str(grid), trace=str(trace),
                       source=snapshot.source.content_sha256, model=MODEL, scene=SCENE,
                       search_ns=search_ns, elapsed_with_evidence_ns=monotonic_ns()-start,
                       diagnostics=diagnostics, targets=[asdict(t) for t in targets],
                       support=proofs, rejected_example=example, execution_permit=False,
                       motion='not_evaluated', feedback='not_evaluated')
            stream.write(json.dumps(row,allow_nan=False)+'\n')
            stream.flush()
    return name


def _source():
    return Path(json.loads(Path('source.json').read_bytes())['path'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cases', type=Path)
    parser.add_argument('reader', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--source', type=Path, default=Path.home()/'robotarm_bags/g10-prescan-20261215-1759')
    parser.add_argument('--workers', type=int, default=1)
    args = parser.parse_args()
    bag, reader = args.source.resolve(), args.reader.resolve()
    if (sha256(args.cases.read_bytes()).hexdigest() != CASES_SHA256
            or sha256((bag/'map.checkpoint').read_bytes()).hexdigest() != CHECKPOINT):
        raise ValueError('ENTRY_INPUT_CHANGED')
    args.output.mkdir()
    os.chdir(args.output)
    snapshot, _ = restore(bag, reader)
    if snapshot.source.map_revision != 1948 or snapshot.source.content_sha256 != CONTENT:
        raise ValueError('WRONG_SNAPSHOT')
    source = dict(source=asdict(snapshot.source), path=str(bag), checkpoint=CHECKPOINT,
                  cases=CASES_SHA256, reader=sha256(reader.read_bytes()).hexdigest(),
                  scope='held_field_screen', model=MODEL, scene=SCENE, workers=args.workers)
    Path('source.json').write_text(json.dumps(source,indent=2))
    with ProcessPoolExecutor(max_workers=args.workers) as workers:
        for name in workers.map(_case, [snapshot]*len(sizes()), sizes()):
            print(name, flush=True)


if __name__ == '__main__':
    main()
