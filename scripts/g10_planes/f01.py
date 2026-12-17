"""Regression on measured inputs and independent, known geometric shapes."""
import json
from pathlib import Path
import sys

import cv2
import numpy as np

from f00 import REPLAY, ROOT, replay
from verify import run


def rotation_controls(out):
    from grid_planes import extract_grid

    y, x = np.indices((60, 90))
    scores = []
    for kind in ('ramp', 'step'):
        for degrees in range(0, 180, 2):
            angle = np.radians(degrees)
            t = (x-45)*np.cos(angle) + (y-30)*np.sin(angle)
            if kind == 'ramp':
                z = np.ceil(68.6+.07*t)*.01
            else:
                z = np.where(t >= 0, .69, .68)
            maps, patches = extract_grid(z, x, y)
            labels = maps['labels']
            if kind == 'ramp':
                recall = float((labels == 1).mean()) if len(patches) == 1 else 0.
            else:
                recall = max(min((labels[t >= 0] == i).mean(), (labels[t < 0] == 3-i).mean())
                             for i in (1, 2)) if len(patches) == 2 else 0.
            if recall < .90:
                np.savez_compressed(out/f'{kind}_{degrees}.npz', height=z, **maps)
            scores.append(dict(degrees=degrees, kind=kind, recall=recall))
    (out/'angles.json').write_text(json.dumps(scores))
    assert len(scores) == 180 and min(s['recall'] for s in scores) >= .90
    return min(s['recall'] for s in scores)


def check(out, args, inputs):
    import luggage_surface_geometry

    cv2.setNumThreads(1)
    package = Path(luggage_surface_geometry.__file__).resolve()
    assert package.is_relative_to(ROOT/'install'), package
    scripts = REPLAY.with_suffix('')
    sys.path.insert(0, str(scripts))
    run(out, 'unit', [sys.executable, '-m','pytest','-q',
        ROOT/'src/luggage_surface_geometry/test',scripts/'test_grid_planes.py'])
    run(out, 'controls', [sys.executable, Path(__file__).with_name('controls_grid.py'), out/'controls'])
    scores = json.loads((out/'controls/scores.json').read_text())
    assert len(scores) == 200
    assert not any(row['fill'] or row['merge'] or row['miss'] for row in scores)
    minimum = min(row['miou'] for row in scores)
    assert minimum >= .90
    results = dict(module=str(package), controls=len(scores), min_iou=minimum,
                   min_recall=rotation_controls(out))
    results.update(replay(out, inputs))
    return results
