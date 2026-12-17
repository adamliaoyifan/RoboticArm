"""R1948 native restore and replay. Never pass archived labels into extraction."""
import gzip
import json
import os
from pathlib import Path
import sys

import numpy as np
from ament_index_python.packages import get_package_prefix
from verify import run, verify_files

ROOT = Path(__file__).resolve().parents[2]
REPLAY = ROOT/'deployment_ws/scripts/plane_replay.sh'


def locate(inputs, suffix):
    matches = [p for p in inputs if p.as_posix().endswith('/'+suffix)]
    if len(matches) != 1:
        raise ValueError(f'expected one input for {suffix}: {matches}')
    return matches[0]


def replay(out, inputs):
    reference = locate(inputs, 'SHA256SUMS').parent
    bag = locate(inputs, 'metadata.yaml').parent
    verify_files(reference, reference/'SHA256SUMS')
    oracle = locate(inputs, 'final/audit.json').parents[1]
    results = {}
    for name, expected, options in [('grid','final',['--prescan-only']),
                                    ('livox','livox-final',['--verify','--bag',bag])]:
        target = out/name
        run(out, name, [REPLAY,*options,'--reference',reference,'--out',target])
        saved = oracle/expected
        with np.load(saved/'maps.npz') as before, np.load(target/'maps.npz') as after:
            assert set(before.files) == set(after.files)
            for key in before.files:
                np.testing.assert_array_equal(after[key], before[key], err_msg=key)
        assert json.loads((target/'planes.json').read_bytes()) == json.loads((saved/'planes.json').read_bytes())
        results[name] = json.loads((target/'result.json').read_text())
    return results


def native(out, inputs):
    reference = locate(inputs, 'SHA256SUMS').parent
    cases = locate(inputs, '4a25856c93/frame.cdr').parents[1]
    oracle = locate(inputs, 'native/native.bin').parent
    observer = Path(get_package_prefix('uld_occ_observer'))/'lib'
    native = out/'native'
    native.mkdir()
    run(out, 'compile', ['g++','-std=c++17','-O3','-Isrc/uld_occ_observer/include',
            '-I/opt/ros/humble/include',Path(__file__).with_name('restore.cpp'),
            observer/'libuld_occ_observer_io.a',observer/'libuld_occ_observer_core.a',
            '-L/opt/ros/humble/lib/'+os.uname().machine+'-linux-gnu',
            '-loctomap','-loctomath','-lcrypto','-lyaml-cpp','-o',native/'restore'])
    with (native/'identity.yaml').open('xb') as stream:
        run(out, 'restore', [native/'restore',reference], cwd=native, stdout=stream)
    assert (native/'native.bin').read_bytes() == (oracle/'native.bin').read_bytes()
    run(out,'query',[sys.executable,Path(__file__).with_name('query.py'),reference,cases],cwd=native)
    for case in ('4a25856c93', '0dc66dcceb'):
        with gzip.open(native/(case+'.csv.gz')) as new, gzip.open(oracle/(case+'.csv.gz')) as old:
            assert new.read() == old.read(), case
        assert json.loads((native/(case+'.json')).read_bytes()) == json.loads((oracle/(case+'.json')).read_bytes())


def check(out, args, inputs):
    verify_files(REPLAY.parent, args.plan/'PROTOTYPE.sha256')
    run(out,'preflight',[sys.executable,'-m','pytest','-q','scripts/g10_planes/test_preflight.py'])
    results = replay(out, inputs)
    native(out, inputs)
    # Score the new outputs in an isolated directory. Do not feed the historical
    # projections or old segmentations into either extraction or native queries.
    oracle = locate(inputs, 'final/audit.json').parents[1]
    (out/'baseline').symlink_to(oracle/'baseline', target_is_directory=True)
    run(out, 'coverage', [sys.executable, oracle/'audit.py', out/'grid'], cwd=out)
    report = json.loads((out/'grid/audit.json').read_bytes())
    assert report == json.loads((oracle/'final/audit.json').read_bytes())
    results['windows'] = report
    from scipy.ndimage import binary_fill_holes
    with np.load(out/'grid/maps.npz') as maps, np.load(out/'native/projection.npz') as native_map:
        p3 = maps['labels'] == 3
        holes = binary_fill_holes(p3) & (native_map['state'] == 'unknown')
        assert int(p3.sum()) == 633 and int(holes.sum()) == 175
        np.savez_compressed(out/'p3.npz', measured=p3, unknown=holes)
    web = ROOT/'deployment_ws/scripts/orin_web_lite'
    for stem in ('test_prescan','test_boxes'):
        run(out,stem,[os.environ['G6_NODE'],stem+'.js'],cwd=web)
    run(out,'web',[sys.executable,'-m','pytest','-q',
            *[web/('test_'+n+'.py') for n in ('box_layer','lite','live_scene')]],
        env=dict(os.environ, PYTHONPATH=str(web.parent)+os.pathsep+os.environ['PYTHONPATH']))
    pin = locate(inputs,'g10-pickup-g5/run1/manifest.json')
    fixture = locate(inputs,'input-'+str(json.loads(pin.read_text())['frames'][0]['stamp_ns'])+'.npz').parent
    tests = ROOT/'src/luggage_perception/test'
    paths = [ROOT,tests,ROOT/'src/luggage_planning/test',ROOT/'deployment_ws/scripts',ROOT/'scripts/production',
             ROOT/'deployment_ws/src/luggage_orin_bringup/test',ROOT/'src/luggage_gazebo']
    plan = locate(inputs, '2026-12-16_g10_pickup_g5/PLAN.sha256').parent
    verify_files(plan, plan/'PLAN.sha256')
    env = dict(os.environ, PLAN=str(plan), G10_PIN=str(pin),G10_FIVE=str(fixture),
               PYTHONPATH=os.pathsep.join([*map(str,paths),os.environ.get('PYTHONPATH','')]))
    for stage in ('geometry','quality'):
        run(out,stage,[sys.executable,'-m','luggage_perception.eval.pickup_replay',
            '--stage',stage,'--out',out/stage],env=env)
        results[stage] = json.loads((out/stage/'metrics.json').read_text())
        assert results[stage]['status'] == 'passed'
    return results
