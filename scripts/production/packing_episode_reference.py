"""Export the offline C2 family or integrate synthetic returns through installed Humble."""
import argparse
import contextlib
import hashlib
import json
from pathlib import Path
import shutil
import sys
import traceback

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from research.packing_newton.episodes.reference import observe
from research.packing_newton.sensors.observer.capture import prepare


def export_cases(manifest, out):
    spec = json.loads(manifest.read_bytes())
    if not json.loads(manifest.with_name('result.json').read_bytes())['passed']:
        raise ValueError('C2_REQUIRED')
    out.mkdir(parents=True)
    source = out/'source'
    for suffix in ['input.json', 'result.json', *(f'F{i}/reconstruction.json' for i in range(4))]:
        dest = source/suffix
        dest.parent.mkdir(exist_ok=True, parents=True)
        shutil.copyfile(manifest.parent/suffix, dest)
    families = {f'F{i}': dict(layout=f'F{i}', family=f'F{i}') for i in range(6)}
    for name, seeds in [('train', range(100, 108)), ('calibration', range(200, 216))]:
        for seed in seeds:
            family = f'{name}-{seed}'
            rng = np.random.default_rng(seed)
            x = float(rng.uniform(.32, .40))
            families[family] = dict(layout='F2', family=family, seed=seed,
                centers_xy_container=[[x, float(rng.uniform(-.64, -.38))],
                                      [x, float(rng.uniform(.08, .30))]])
    for key, payload in families.items():
        folder = out/key
        folder.mkdir()
        (folder/'case.json').write_text(json.dumps(payload, sort_keys=True))
    (out/'families.json').write_text(json.dumps(families, indent=2))
    scene = spec['scene']
    (out/'scene.json').write_text(json.dumps(scene, sort_keys=True))
    training = dict(mode='p09', geometry=scene['geometry_descriptor']['geometry_hash'],
                    root=str(out.resolve()), reserved_families=['Q', 'site'])
    for split in ('train', 'calibration'):
        training[split] = [dict(case=case, family=family['family'], seed=family['seed'])
                           for case, family in families.items() if case.startswith(split+'-')]
    (out/'training.json').write_text(json.dumps(training, indent=2))
    print(json.dumps(dict(cases=len(families), input_sha256=hashlib.sha256(manifest.read_bytes()).hexdigest(),
                          scope='C2 synthetic only')))


def serve(args):
    from luggage_planning.joint_operation.ranker_selection import validate_selection
    from luggage_planning.joint_operation.ranker_client import open_ranker
    scene = json.loads((args.root/'scene.json').read_bytes())
    geometry = scene['geometry_descriptor']['geometry_hash']
    selection = validate_selection(args.position_ranker, args.policy_weights, 'batched', geometry)
    for key in ('weights_sha256', 'manifest_sha256'):
        expected = getattr(args, key)
        if expected and expected != getattr(selection, key):
            raise ValueError('POLICY_CHANGED_BEFORE_SHARD_START:' + key)
    context = prepare(scene, args.out/'observer-build')
    with open_ranker(selection, geometry) as ranker:
        print(json.dumps(dict(selection=vars(selection), receipt=ranker.receipt if ranker else None)),
              flush=True)
        for line in sys.stdin:
            try:
                req = json.loads(line)
                with contextlib.redirect_stdout(sys.stderr):
                    result = observe(context, scene, req, ranker, ray_store=args.out/'.observer-rays')
                print(json.dumps(result, allow_nan=False), flush=True)
            except Exception as error:
                traceback.print_exc(file=sys.stderr)
                print(json.dumps(dict(error=str(error))), flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    operation = parser.add_mutually_exclusive_group(required=True)
    operation.add_argument('--manifest', type=Path)
    operation.add_argument('--serve', action='store_true')
    parser.add_argument('--root', type=Path)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--position-ranker', default='native')
    parser.add_argument('--policy-weights', default='')
    parser.add_argument('--weights-sha256', default='')
    parser.add_argument('--manifest-sha256', default='')
    args = parser.parse_args()
    if args.serve:
        serve(args)
    else:
        export_cases(args.manifest, args.out)
