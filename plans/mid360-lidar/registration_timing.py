#!/usr/bin/python3
"""Offline timing probe, run from workspace root. See REGISTRATION.md."""
import json
import os
import platform
import resource
import subprocess
import sys
from datetime import datetime, timezone
from pathlib import Path
from time import perf_counter

import numpy as np
import open3d as o
from scipy.spatial import cKDTree
import scipy

here = Path(__file__).resolve().parent
sys.path.insert(0, 'src/luggage_perception/scripts/lidar_deskew_eval')
import evaluate as ev
import _teaserpp as te

reg = o.pipelines.registration
COARSE = float(os.environ.get("COARSE_M", ".05"))


def save(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + '\n')


def prepare(x, size):
    p = o.geometry.PointCloud(o.utility.Vector3dVector(x)).voxel_down_sample(size)
    p.estimate_normals(o.geometry.KDTreeSearchParamHybrid(2 * size, 30))
    return p


def features(p):
    return np.asarray(reg.compute_fpfh_feature(
        p, o.geometry.KDTreeSearchParamHybrid(5*COARSE, 100)).data).T.copy()


def icp(a, b, init, coarse=False):
    return reg.registration_icp(a, b, .08 if coarse else .04, init,
                                reg.TransformationEstimationPointToPlane(),
                                reg.ICPConvergenceCriteria(max_iteration=6 if coarse else 10))


def measure(src, dst):
    # Previous scan already preprocessed. Build the fine and coarse targets outside timing.
    fine_dst, coarse_dst = prepare(dst, .02), prepare(dst, COARSE)
    fd = features(coarse_dst)
    tree = cKDTree(fd)
    times = {}

    def run(name, fn, *args):
        t = perf_counter()
        value = fn(*args)
        times[name] = (perf_counter() - t)*1000
        return value

    fine = run('fine_prep', prepare, src, .02)
    coarse = run('coarse_prep', prepare, src, COARSE)
    direct = run('direct_icp', icp, fine, fine_dst, np.eye(4))
    rough = run('coarse_icp', icp, coarse, coarse_dst, np.eye(4), True)
    multi = run('multiscale_fine', icp, fine, fine_dst, rough.transformation)
    fs = run('fpfh', features, coarse)

    def mutual():
        distances, idx = tree.query(fs, workers=4)
        reverse = cKDTree(fs).query(fd, workers=4)[1]
        valid = np.flatnonzero(reverse[idx] == np.arange(len(fs)))
        chosen = valid[np.argsort(distances[valid])[:300]]
        return (np.asarray(coarse.points)[chosen].T, np.asarray(coarse_dst.points)[idx[chosen]].T,
                len(valid))

    a, b, mutual_count = run('matching', mutual)
    if a.shape[1] < 3:
        raise ValueError('too few mutual correspondences')

    def solve():
        params = te.RobustRegistrationSolver.Params()
        params.noise_bound = .05
        params.estimate_scaling = False
        params.inlier_selection_mode = te.InlierSelectionMode.PMC_EXACT
        solver = te.RobustRegistrationSolver(params)
        solver.solve(a, b)
        sol = solver.getSolution()
        pose = np.eye(4)
        pose[:3, :3], pose[:3, 3] = sol.rotation, sol.translation
        if not np.isclose(np.linalg.det(pose[:3, :3]), 1):
            raise ValueError('invalid rotation')
        return pose

    init = run('teaser', solve)
    refined = run('teaser_fine', icp, fine, fine_dst, init)
    times['fk_icp'] = times['fine_prep'] + times['direct_icp']
    prep = times['fine_prep'] + times['coarse_prep']
    times['fk_multiscale'] = prep + times['coarse_icp'] + times['multiscale_fine']
    times['global_icp'] = prep + sum(times[k] for k in ['fpfh', 'matching', 'teaser', 'teaser_fine'])
    results = {key: dict(T=v.transformation.tolist(), fitness=v.fitness, rmse=v.inlier_rmse)
               for key, v in [('direct', direct), ('rough', rough), ('multi', multi), ('global', refined)]}
    return dict(ms=times, coarse_n=[len(coarse.points),len(coarse_dst.points)],
                fine_n=[len(fine.points),len(fine_dst.points)], mutual_n=mutual_count,
                used_n=a.shape[1], init=init.tolist(), outputs=results,
                status='over_period' if max(times.values()) > 100 else 'within_period')


def main():
    bag, build, out = map(Path, sys.argv[1:])
    out.mkdir(parents=True, exist_ok=True)
    pairs = json.loads((here/'registration_pairs.json').read_text())
    cases = {i: band for band, ids in pairs.items() for i in ids}
    manifest = dict(coarse_m=COARSE,start=datetime.now(timezone.utc).isoformat(), command=sys.argv,
                    git=subprocess.check_output(['git','rev-parse','HEAD'], text=True).strip(),
                    dirty=len(subprocess.check_output(['git','status','--porcelain']).splitlines()),
                    open3d=o.__version__, scipy=scipy.__version__, numpy=np.__version__,
                    python=platform.python_version(), platform=platform.platform(),
                    cpu=next(s.strip() for s in Path('/proc/cpuinfo').read_text().splitlines()
                             if s.startswith('model name')), omp=te.OMP_MAX_THREADS,
                    threads={k: os.getenv(k) for k in ['OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS']},
                    hashes={p.name:ev.sha(p) for p in [Path(__file__),here/'registration_pairs.json',
                            Path(ev.__file__),Path(te.__file__)]}, seed=None, capture_complete=False,
                    replay_possible=False, inventory=['manifest.json','summary.json','trace.jsonl'])
    m = out/'manifest.json'
    save(m, manifest)
    digest = ev.sha(bag)
    if digest != (here/'bags.sha256').read_text().split('teleop_jerk5/')[0].split()[-1]:
        raise ValueError('unexpected MCAP hash')
    manifest.update(bag_sha256=digest, bag_bytes=bag.stat().st_size)
    if not (build/'robot.urdf').exists():
        ev.build(build)
    sys.path.insert(0,str(build))
    import _deskew
    srdf = Path('src/elfin_moveit_config/config/S20.srdf')
    manifest['hashes'].update({p.name:ev.sha(p) for p in [build/'robot.urdf',srdf,Path(_deskew.__file__)]})
    save(m,manifest)
    replay = _deskew.Replay((build/'robot.urdf').read_text(),srdf.read_text())
    q = ev.joints(bag)
    rows = []
    prev = None
    trace = out/'trace.jsonl'
    with trace.open('x') as stream:
        for i, (schema, msg) in enumerate(ev.records(bag, ev.LIDAR_TOPIC)):
            if i not in cases and i-1 not in cases:
                continue
            t = perf_counter()
            ns, p = ev.cloud(schema,msg)
            stamp = ns*1e-9
            ts = p['timestamp']*1e-9
            lo,hi = min(stamp,ts.min()),max(stamp,ts.max())
            left,right = np.searchsorted(q[:,0],[lo-.11,hi+.11])
            band, speed = ev.motion(q[left:right],lo,hi)
            trajectory = [(j[0],j[1:]) for j in q[left:right]]
            slices, corrected, buf = replay.scan(trajectory,stamp,p.tobytes(),0.,False)
            xyz = np.frombuffer(buf,dtype=np.float64).reshape(-1,7)[:,4:].copy()
            meta = dict(index=i, ns=ns, log_ns=msg.log_time, raw=len(p), kept=len(xyz),
                        slices=slices, corrected=corrected, joints=[int(left),int(right)],
                        band=band, rad_s=speed, decode_fk_ms=(perf_counter()-t)*1000)
            if i-1 in cases:
                old, target = prev
                if old['index'] != i-1 or band != cases[i-1] or old['band'] != band or not 0 < ns-old['ns'] < 130000000:
                    raise ValueError('unexpected pair')
                if not rows:
                    measure(xyz,target)
                row = dict(src=meta,dst=old,**measure(xyz,target))
                rows.append(row)
                print(json.dumps(row,allow_nan=False),file=stream,flush=True)
            prev = meta,xyz
    if len(rows)!=60 or trace.stat().st_size>1_950_000 or len(trace.read_text().splitlines())!=len(rows):
        raise ValueError('incomplete trace or over budget')
    summary = {}
    for band in ['all',*pairs]:
        group = [r for r in rows if band=='all' or r['src']['band']==band]
        stats = {k:np.round(np.percentile([r['ms'][k] for r in group],[50,95,100]),3).tolist()
                 for k in rows[0]['ms']}
        over = {k:sum(r['ms'][k]>100 for r in group) for k in ('fk_icp','fk_multiscale','global_icp')}
        angles = {}
        for mode in ['direct', 'multi', 'global']:
            R = np.array([r['outputs'][mode]['T'] for r in group])[:, :3, :3]
            angle = np.degrees(np.arccos(np.clip((R.trace(axis1=1, axis2=2)-1)/2, -1, 1)))
            angles[mode] = dict(deg_p50_p95_max=np.round(np.percentile(angle, [50,95,100]),5).tolist(),
                                above_1deg=int((angle>1).sum()))
        summary[band] = dict(rotation_from_fk=angles,n=len(group),ms_p50_p95_max=stats,over_100_ms=over,
                             median_counts={k:np.median([r[k] for r in group],axis=0).tolist()
                                            for k in ['coarse_n','fine_n','mutual_n','used_n']})
    save(out/'summary.json',summary)
    manifest.update(end=datetime.now(timezone.utc).isoformat(),capture_complete=True,replay_possible=True,
                    trace_bytes=trace.stat().st_size,peak_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
                    cpu_s=__import__('time').process_time(),teardown='offline, files closed, no ROS participants')
    save(m,manifest)
    print(summary['all'])


if __name__=='__main__':
    main()
