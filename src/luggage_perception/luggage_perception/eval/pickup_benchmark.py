"""Paired, single-consumer Orin timing run on two independently built worktrees."""
import json
import os
from pathlib import Path
from queue import Queue
import resource
import subprocess
import sys
import time

import numpy as np

from luggage_perception.eval.pickup_samples import load_inputs, model_for, sha
from luggage_perception.eval.pickup_replay import git, save
from luggage_perception import suction_patch_evaluator as kernel
from luggage_perception.suction_work_queue import SuctionWorker


def environment():
    cpu = Path('/sys/devices/system/cpu')
    temperatures = {}
    for sensor in Path('/sys/class/thermal').glob('thermal_zone*/temp'):
        try:
            with sensor.open('rb', buffering=0) as stream:
                value = stream.read(64)
            temperatures[sensor.parent.name] = int(value) if value else None
        except OSError:
            temperatures[sensor.parent.name] = None
    if not any(temperatures.values()):
        raise ValueError('no temperature samples')
    return dict(revision=git('rev-parse','HEAD'), root=str(Path.cwd()), kernel=kernel.__file__,
                cpu_count=os.cpu_count(), cores=sorted(os.sched_getaffinity(0)), numpy=np.__version__,
                power=subprocess.check_output(['nvpmodel','-q'], text=True).strip(),
                governors=[p.read_text().strip() for p in sorted(cpu.glob('cpu*/cpufreq/scaling_governor'))],
                temperature_mC=temperatures, clock=str(time.get_clock_info('monotonic')),
                uptime=Path('/proc/uptime').read_text(), rss_kib=resource.getrusage(0).ru_maxrss)


def ridge():
    import test_suction_patch_evaluator as fixture
    case = fixture.make_b4_case(fixture.NadirRenderer(), 'ridge', 11, 1.)
    comp = fixture.isolate_depth_component(case.depth_mm, bbox=case.bbox)
    x, y, r, b = case.bbox
    region = np.zeros(case.depth_mm.shape, bool)
    region[y:b, x:r] = True
    top = fixture.estimate_dynamic_top_surface(case.depth_mm, comp.mask, fixture.INTR, case.mat4,
        stamp=case.stamp, frame=case.frame, instance_region=region)
    evaluator = kernel.SuctionPatchEvaluator(fixture.make_model(.18))
    times = []
    reference = None
    for i in range(-1,20):
        timing = {}
        start = time.monotonic()
        evaluator.update(case.depth_mm, fixture.INTR, case.mat4, top, region,
                         case.stamp+max(i,0), case.frame, 'box-1', 7, timing)
        elapsed = (time.monotonic()-start)*1000
        result = evaluator.copy_output()
        if reference is None:
            reference = result.rejected
        if (not result.ok or result.accepted or not reference or result.rejected != reference
                or timing['suction_candidates_evaluated'] != 81):
            raise ValueError(('invalid ridge scan', timing))
        if i >= 0:
            times.append(dict(ms=elapsed, **timing))
    return dict(times=times, rejected=reference, p95_ms=np.percentile([r['ms'] for r in times],95))


def stream():
    root = Path.cwd()
    _, frames, preview = load_inputs(root)
    ev = kernel.SuctionPatchEvaluator(model_for(root, 'g10'))
    queue = Queue()
    dropped = []

    def process(raw):
        frame = raw.corrected(preview)
        _, top = frame.fit()
        result, timing = frame.evaluate(ev, top)
        queue.put((frame.stamp_ns, result.accepted[0].center_world, timing))

    worker = SuctionWorker(process, queue.put, dropped.append, lambda *_: False)
    rows = []
    try:
        for i in range(66):
            raw = frames[i%5]
            tick = time.monotonic()
            if i == 6:
                start = tick
            worker.submit(raw)
            result = queue.get(timeout=10)
            end = time.monotonic()
            if isinstance(result, Exception):
                raise result
            stamp, center, timing = result
            if stamp != raw.stamp_ns or dropped:
                raise ValueError('stream lost or reordered acquisition')
            rows.append(dict(ns=stamp, center=center, ms=(end-tick)*1000, **timing))
    finally:
        if not worker.close():
            raise TimeoutError('stuck consumer')
    return dict(rows=rows, fps=60/(end-start), warmup=6, measured=60, max_outstanding=1,
                remaining=queue.qsize(), drops=len(dropped))


def worker(out):
    base = Path.cwd()
    if git('status', '--porcelain'):
        raise ValueError('dirty benchmark tree')
    for pkg in ('luggage_perception', 'luggage_description'):
        mod = __import__(pkg)
        here = Path(mod.__file__).parent
        if not here.is_relative_to(base/'install'/pkg):
            raise ValueError(('wrong overlay', here))
        for path in (base/'src'/pkg/pkg).glob('*.py'):
            if sha(path) != sha(here/path.name):
                raise ValueError(('stale installation', path))
    before = environment()
    save(out/'environment.json', before)
    save(out/'ridge.json', ridge())
    save(out/'stream.json', stream())
    save(out/'after.json', environment())


def soak():
    from test_pickup_floor import acquisition, measure, PickupFloorSession
    floor, _, top = acquisition()
    session = PickupFloorSession()
    measure(session, floor, top)
    ref = session.reference
    if ref is None:
        raise ValueError('floor initialization failed')
    t0 = time.monotonic()
    count = 0
    while time.monotonic()-t0 < 30:
        measure(session, floor, top, stamp_ns=101+count)
        count += 1
        if session.reference is not ref or session.fit_count != 1 or session.issue_count != 1:
            raise ValueError('floor changed')
    return dict(elapsed=time.monotonic()-t0, queries=count, fits=session.fit_count, refits=0)


def read(path):
    return json.loads(path.read_bytes())


def compare(parent, current):
    paths = {p.name for p in parent.glob('*.npz')}
    if not paths or paths != {p.name for p in current.glob('*.npz')}:
        raise ValueError('incomplete comparison')
    count = 0
    for name in sorted(paths):
        if sha(parent/name) == sha(current/name):
            continue
        with np.load(parent/name) as a, np.load(current/name) as b:
            if set(a.files) != set(b.files):
                raise ValueError(name)
            for field in a.files:
                if a[field].dtype.kind == 'f':
                    np.testing.assert_allclose(a[field], b[field], rtol=0, atol=1e-6, err_msg=name+field)
                else:
                    np.testing.assert_array_equal(a[field], b[field], err_msg=name+field)
        count += 1
    for name in ['frames.jsonl', 'windows.csv'] + [p.name for p in parent.glob('*-*.json')]:
        if sha(parent/name) != sha(current/name):
            raise ValueError(('rank, rejection or diagnostic changed',name))
    return dict(arrays=len(paths), nonidentical_archives=count, frames=111)


def overlay(tree):
    libs = [tree/'src/luggage_perception/test']
    for pkg in ('luggage_perception','luggage_description'):
        lib, = (tree/'install'/pkg).glob('local/lib/python*/dist-packages')
        libs.append(lib)
    return dict(os.environ, PYTHONPATH=os.pathsep.join(map(str,libs)),
                OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', PYTHONDONTWRITEBYTECODE='1')


def performance(root, parent, report):
    if not parent or git('rev-parse','g10-g5/d05') != parent or git('merge-base','HEAD',parent) != parent:
        raise ValueError('D05 parent not pinned')
    base, = [Path(line[9:]) for block in git('worktree','list','--porcelain').split('\n\n')
             if f'HEAD {parent}' in block for line in block.splitlines() if line.startswith('worktree ')]
    baseline = None
    values = []
    for pair in range(5):
        results = []
        for label, tree in [('parent',base),('current',root)]:
            out = report.out / f'{pair}-{label}'
            out.mkdir()
            with (out/'run.log').open('x') as log:
                subprocess.run([sys.executable,__file__,str(out)], cwd=tree, env=overlay(tree),
                               stdout=log, stderr=subprocess.STDOUT, timeout=300, check=True)
            for env in map(read, (out/'environment.json',out/'after.json')):
                key = [env[k] for k in ('cpu_count','cores','numpy','power','governors','clock')]
                if baseline is None:
                    baseline = key
                if key != baseline or env['revision'] != (parent if label == 'parent' else git('rev-parse','HEAD')):
                    raise ValueError('changed timing environment')
            scan, rate = read(out/'ridge.json'), read(out/'stream.json')
            results.append(dict(p95=scan['p95_ms'],fps=rate['fps']))
            report.frame(dict(pair=pair, label=label, **results[-1]))
            report.timings.append(scan['times'])
            for i,row in enumerate(rate['rows']):
                report.windows.writerow((row['ns'], label, i, '', '', pair, json.dumps(row)))
            if label == 'current':
                old = report.out/f'{pair}-parent'
                if scan['rejected'] != read(old/'ridge.json')['rejected']:
                    raise ValueError('ridge rejections changed')
                for a,b in zip(rate['rows'],read(old/'stream.json')['rows']):
                    np.testing.assert_allclose(a['center'],b['center'],atol=1e-6,rtol=0)
        values.append(dict(old=results[0], new=results[1], ratio=results[1]['fps']/results[0]['fps']))
    ratios = [v['ratio'] for v in values]
    metrics = dict(pairs=values, median_ratio=np.median(ratios), worst_ratio=min(ratios), soak=soak())
    for tree, label in [(base,'old'), (root,'new')]:
        target = report.out/label
        with (report.out/(label+'.log')).open('x') as log:
            subprocess.run([sys.executable,'-m','luggage_perception.eval.pickup_replay','--stage',
                            'quality','--out',str(target)], cwd=tree, env=overlay(tree),
                           stdout=log, stderr=subprocess.STDOUT, timeout=900, check=True)
        if read(target/'metrics.json')['status'] != 'passed':
            raise ValueError('unscored replay')
    metrics['comparison'] = compare(report.out/'old',report.out/'new')
    for label in ('old','new'):
        samples = [v[label]['p95'] for v in values]
        metrics[label+'_p95_ms'] = [min(samples),np.median(samples),max(samples)]
    save(report.out/'paired.json',metrics)
    if max(metrics['new_p95_ms']) >= 25 or np.median(ratios) < .95:
        raise ValueError('latency or throughput outside budget')
    return metrics


if __name__ == '__main__':
    worker(Path(sys.argv[1]))
