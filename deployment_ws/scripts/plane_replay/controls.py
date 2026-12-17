"""Reproducible synthetic geometry and consistency checks for the offline prototype."""
from pathlib import Path
import json
import sys
import cv2
import numpy as np
from scipy.optimize import linear_sum_assignment

from luggage_mapping.lidar_surface import Surface
from decompose import extract
from recording import SHAPE, ORIGIN, STEP


def fixture(kind, seed):
    rng = np.random.default_rng(seed)
    row, col = np.indices(SHAPE)
    x, y = ORIGIN[0]+(col+.5)*STEP, ORIGIN[1]+(row+.5)*STEP
    angle = rng.uniform(.25, 1.25)
    coordinate = (col-74)*np.cos(angle)+(row-98)*np.sin(angle)
    inside = (col>=24) & (col<124) & (row>=58) & (row<138)
    height = np.full(SHAPE, .65+rng.uniform(0, .01))
    truth = inside.astype(int)
    if kind == 'ramp':
        height += STEP*coordinate*np.tan(np.radians(4))
    elif kind == 'gap':
        truth[inside & (col>=75)] = 2
        truth[(col==74) | (col==73)] = 0
    else:
        truth[inside & (coordinate>0)] = 2
        height[truth==2] += int(kind)*.001
    truth[rng.random(SHAPE)<.05] = 0
    truth[90:100,45:55] = 0
    xyz = np.column_stack((x[truth>0],y[truth>0],height[truth>0]))
    model = Surface(1.47, source='fixture', clock='synthetic', generation=1)
    for stamp in range(1, 11):
        frame = xyz.copy()
        frame[:, 2] += rng.normal(0., .003, len(frame))
        model.update(frame, stamp, np.eye(4), 1)
    return model.snapshot(), truth, height


def score(labels, truth):
    overlap = np.zeros((labels.max(), truth.max()), int)
    for i in range(len(overlap)):
        overlap[i] = np.bincount(truth[labels==i+1], minlength=truth.max()+1)[1:]
    denom = np.bincount(truth.ravel())[1:]
    merged = ((overlap / denom >= .20).sum(axis=1)>1).any()
    union = np.bincount(labels.ravel())[1:,None]+denom-overlap
    matrix = overlap/union
    pair = linear_sum_assignment(-matrix)
    return dict(merged=bool(merged), matched_iou=float(matrix[pair].sum()/truth.max()),
                missed=int(truth.max()-len(pair[0])), patches=int(labels.max()),
                false_fill=int(np.sum((truth==0)&(labels>0))))


def run(folder):
    cv2.setNumThreads(1)
    folder.mkdir(parents=True, exist_ok=False)
    # Repeated evidence and ambiguous columns must stay separate.
    q = Surface(1.47, source='fixture', clock='synthetic', generation=1)
    stamps = iter(range(1, 5))
    a = np.tile([0.,0.,.65], (6,1))
    q.update(a, next(stamps), np.eye(4), 1)
    assert not np.isfinite(q.snapshot()[2]).any()
    q.update(a, next(stamps), np.eye(4), 1)
    before = q.snapshot()
    assert np.isclose(before[2,98,74], .65)
    q.update(a+[0.,0.,.1], next(stamps), np.eye(4), 1)
    q.update(a+[0.,0.,.1], next(stamps), np.eye(4), 1)
    assert q.snapshot()[6,98,74] == 1 and before[6,98,74] == 0
    rows, failures = [], []
    for kind in ['10','20','40','ramp','gap']:
        for seed in range(100,120):
            stats, truth, height = fixture(kind, seed)
            for variant in ['raw','rounded']:
                data = stats.copy()
                if variant == 'rounded':
                    data[2] = np.ceil(data[2]/STEP)*STEP
                maps, _ = extract(data)
                labels = maps['labels']
                result = score(labels, truth)
                rows.append(dict(kind=kind, variant=variant, seed=seed, **result))
                failed = result['false_fill'] or (variant=='raw' and (
                    result['merged'] or result['missed'] or
                    (kind=='ramp' and result['matched_iou'] < .9)))
                if failed or seed == 100:
                    np.savez_compressed(folder/f'{variant}_{kind}_{seed}.npz',
                                        stats=data, truth=truth, height=height, labels=labels)
                if failed:
                    failures.append((kind, seed, variant))
        for variant in ('raw','rounded'):
            group = [r for r in rows if r['kind']==kind and r['variant']==variant]
            print(kind, variant, 'merges', sum(r['merged'] for r in group),
                  'mean IoU', round(np.mean([r['matched_iou'] for r in group]),4),
                  'missing patches', sum(r['missed'] for r in group),
                  'false fills', sum(r['false_fill'] for r in group), flush=True)
    (folder/'controls.json').write_text(json.dumps(rows, indent=2))
    if failures:
        raise AssertionError(failures)


if __name__ == '__main__':
    run(Path(sys.argv[1]))
