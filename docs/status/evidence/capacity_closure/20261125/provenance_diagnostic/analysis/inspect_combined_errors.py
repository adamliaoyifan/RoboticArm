"""Locate errors without changing the previously frozen acceptance gates."""
import importlib.util
import json
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parent
OLD = ROOT.parents[1] / 'g3_failure_review'

def module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    result = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(result)
    return result

loader = module('loader', OLD / 'qualify_native_patch_g7.py')
geometry = module('geometry', OLD / 'lidar_plane_controls/analyze.py')
plan = json.loads((ROOT / 'native_plane/plan.json').read_text())
rows = []
for label, baseline, center, half in (
    ('raised', ROOT / 'native_plane/raised', plan['source']['container_xyz'][:2], .1),
    ('old_raised', OLD / 'native_g7/patched_raised', [.385, -.215], .15),
):
    before = loader.load(baseline)
    after = loader.load(ROOT / 'sensor_direction/native01' / ('combined_' + label))
    results = []
    for data in (before, after):
        with np.errstate(invalid='ignore', divide='ignore'):
            direction = (data['world'] - data['origin']) / data['ranges'][..., None]
            plane = (data['floor'] - data['origin'][2]) / direction[..., 2]
        plane = np.where(plane > 0, plane, np.inf)
        lower = np.array([center[0] - half, center[1] - half, data['floor']])
        upper = np.array([center[0] + half, center[1] + half, data['floor'] + .03])
        box = geometry.first_box(data['origin'], direction.reshape(-1, 3), lower, upper).reshape(32, 360)
        expected = np.minimum(plane, box)
        results.append((expected, np.abs(data['ranges'] - expected), box < plane))
    valid = before['finite'] & after['finite'] & np.isfinite(results[0][0]) & np.isfinite(results[1][0])
    delta = np.where(valid, results[1][1] - results[0][1], -np.inf)
    for index in np.argsort(delta.ravel())[-12:][::-1]:
        row, col = np.unravel_index(index, delta.shape)
        rows.append(dict(case=label, row=int(row), column=int(col),
            old_range_m=float(before['ranges'][row,col]), new_range_m=float(after['ranges'][row,col]),
            old_error_m=float(results[0][1][row,col]), new_error_m=float(results[1][1][row,col]),
            expected_range_m=float(results[1][0][row,col]),
            obstacle=bool(results[1][2][row,col]),
            endpoint=after['world'][row,col].tolist(),
            floor_height_error_m=float(after['world'][row,col,2]-after['floor'])))
(ROOT / 'sensor_direction/native01/error_locations.json').write_text(json.dumps(rows, indent=2)+'\n')
print(json.dumps(rows[:3] + rows[12:15], indent=2))
