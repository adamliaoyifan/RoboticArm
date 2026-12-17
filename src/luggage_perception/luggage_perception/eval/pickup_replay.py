"""Offline pickup replay and comparison. No service calls or motion requests."""
import argparse
from collections import Counter
import csv
import hashlib
import json
import os
from pathlib import Path
import platform
import subprocess
import time

import numpy as np

from luggage_perception.suction_patch_evaluator import SuctionPatchEvaluator
from .pickup_samples import geometry_poses, load_inputs, model_for, sha, spread


def encode(value):
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, np.ndarray):
        return value.tolist()
    raise TypeError(type(value).__name__)


def canonical(value):
    return json.dumps(value, default=encode, allow_nan=False, sort_keys=True)


def save(path, value):
    path.write_text(json.dumps(value, default=encode, allow_nan=False, indent=2) + '\n')


class Report:
    def __init__(self, out, files):
        self.out = out
        self.frames = files.enter_context((out / 'frames.jsonl').open('x'))
        self.windows = csv.writer(files.enter_context((out / 'windows.csv').open('x', newline='')))
        self.windows.writerow(('stamp_ns', 'case', 'id', 'u_m', 'v_m', 'result', 'metrics'))
        self.timings = []

    def frame(self, record):
        print(canonical(record), file=self.frames, flush=True)

    def dump(self, key, capture, component, top, result):
        domain = result.observed_top_domain
        np.savez_compressed(self.out / f'{key}-{capture.stamp_ns}.npz',
                            depth=capture.depth, mask=capture.mask, transform=capture.transform,
                            component=component.mask, plane_labels=top.plane_labels,
                            winning_patch=top.winning_patch_mask, support=domain.valid_cells,
                            origin_uv=domain.origin_uv, normal=domain.normal_world,
                            u=domain.u_axis_world, v=domain.v_axis_world,
                            plane_d=domain.plane_offset_world_m)


def legacy_scan(capture, evaluator, name, report=None):
    component, top = capture.fit()
    result, timing = capture.evaluate(evaluator, top)
    domain = result.observed_top_domain
    if result.accepted or len(result.rejected) != timing['suction_candidates_total']:
        raise ValueError(f'{name}: incomplete legacy rejection set')
    if report:
        report.dump(name, capture, component, top, result)
        report.timings.append(timing)
    rows = sorted(result.rejected)
    centers = []
    for key, reason, metrics in rows:
        ij = np.array([int(x) for x in key[1:].split('_')])
        centers.append(ij)
        if report:
            u, v = domain.origin_uv + (ij + .5) * domain.cell_size_m
            report.windows.writerow((capture.stamp_ns, name, key, u, v, reason, canonical(metrics)))
    from luggage_perception.measured_foam import supported_centers
    supported = supported_centers(domain, evaluator.contact_model, *np.asarray(centers).T)
    return dict(case=name, observed=int(supported.sum()), windows=len(rows),
                reasons=Counter(row[1] for row in rows),
                digest=hashlib.sha256(canonical(rows).encode()).hexdigest(),
                support_sha256=hashlib.sha256(domain.valid_cells.tobytes()).hexdigest()), top


def baseline(root, spec, captures, preview, limits, report):
    def run(output):
        rows = []
        for pinned, raw in zip(spec['frames'], captures):
            frame = raw.corrected(preview)
            current = dict(stamp_ns=raw.stamp_ns)
            for name, data, policy in [('raw', raw, 'g4'), ('corrected', frame, 'g4'),
                                       ('strict', frame, 'dynamic')]:
                evaluator = SuctionPatchEvaluator(model_for(root, policy), diagnostic_limit=4096)
                record, top = legacy_scan(data, evaluator, name, output)
                current[name] = record
            if current['corrected']['support_sha256'] != pinned['domain_sha256']:
                raise ValueError('legacy whole-cell support differs from frozen G4')
            current.update(geometry_poses(frame, top, frame.box(top)))
            rows.append(current)
            if output:
                output.frame(current)
        return rows

    from .pickup_controls import fingerprints
    save(report.out / 'controls.json', fingerprints())
    first = run(report)
    if canonical(first) != canonical(run(None)):
        raise ValueError('cold-start disagreement')
    counts = [sum(r[name]['windows'] for r in first) for name in ('raw', 'corrected')]
    counts.append(sum(r['corrected']['reasons']['SUCTION_REJECT_ADJACENT_STEP'] for r in first))
    supported = [r['corrected']['observed'] for r in first]
    if counts != [2265, 2175, 1542] or supported != [2, 0, 0, 0, 0]:
        raise ValueError(('legacy counts', counts, supported))
    return dict(raw=counts[0], corrected=counts[1], adjacent_step=counts[2], observed=supported,
                accepted=0, repeats=2, pick_pose=spread(first, 'pick_pose', limits),
                contact_preview=spread(first, 'contact_preview', limits))


def git(*args):
    return subprocess.check_output(['git', *args], text=True).strip()


def main():
    from contextlib import ExitStack
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--stage', required=True, choices=['baseline', 'geometry', 'quality', 'performance', 'integration'])
    parser.add_argument('--out', required=True, type=Path)
    parser.add_argument('--parent')
    opts = parser.parse_args()
    out = opts.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    if any(out.iterdir()):
        parser.error('use an empty output directory')
    root = Path(git('rev-parse', '--show-toplevel'))
    manifest = dict(stage=opts.stage, revision=git('rev-parse', 'HEAD'), dirty=git('status', '--porcelain'),
                    root=str(root), module=__file__, environment=platform.platform(), numpy=np.__version__,
                    execution_authorized=False, started_ns=time.time_ns())
    save(out / 'manifest.json', manifest)
    try:
        with ExitStack() as files:
            report = Report(out, files)
            spec, frames, preview = load_inputs(root)
            limits_file = Path(os.environ['PLAN']) / 'pick_pose_limits.json'
            limits = json.loads(limits_file.read_bytes())
            manifest.update(inputs=spec, limits=limits, pin_sha256=sha(Path(os.environ['G10_PIN'])),
                            limits_sha256=sha(limits_file))
            save(out / 'manifest.json', manifest)
            from .pickup_geometry import geometry
            from .pickup_quality import quality
            from .pickup_integration import integration
            if opts.stage == 'performance':
                from .pickup_benchmark import performance
                result = performance(root, opts.parent, report)
            else:
                stage = {'baseline': baseline, 'geometry': geometry, 'quality': quality, 'integration': integration}[opts.stage]
                result = stage(root, spec, frames, preview, limits, report)
            save(out / 'timing.json', report.timings)
    except Exception as error:
        save(out / 'metrics.json', dict(status='not_evaluated' if isinstance(
            error, (FileNotFoundError, KeyError)) else 'failed', error=str(error)))
        raise
    result['status'] = 'passed' if not manifest['dirty'] else 'rehearsal'
    save(out / 'metrics.json', result)
    print(canonical(result))


if __name__ == '__main__':
    main()
