"""Score already frozen OCC predictions without feeding references to the estimator."""
import argparse
import json
from pathlib import Path

import numpy as np


def score(masks, lidar, reference):
    result = {}
    for plane in ('p1', 'p3'):
        for ring in ('4', '8'):
            key = plane + '_ring' + ring
            selected = masks[plane + '_mask' + ring]
            predicted = masks[plane + '_z_container_m'][selected] - .53
            assert np.isfinite(predicted).all()
            result[key] = {}
            for name in ('maps', 'integrated', 'even', 'odd', 'first_half', 'second_half'):
                with np.load(lidar / (name + '.npz')) as frame:
                    errors = abs(frame['height_m'][selected] - predicted) * 1000
                valid = errors[np.isfinite(errors)]
                if not valid.size:
                    raise ValueError(f'{key} {name} not_evaluated')
                metrics = dict(n=len(valid), missing=len(errors)-len(valid),
                               within10=int((valid <= 10.000000001).sum()),
                               mean_mm=float(valid.mean()), p95_mm=float(np.percentile(valid, 95)))
                for field, value in metrics.items():
                    expected = reference[key][name][field]
                    np.testing.assert_allclose(value, expected, rtol=0,
                        atol=.001 if field.endswith('_mm') else 0, err_msg=f'{key} {name} {field}')
                result[key][name] = metrics
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ('masks', 'lidar', 'reference', 'output'):
        parser.add_argument(arg, type=Path)
    args = parser.parse_args()
    with np.load(args.masks) as frozen:
        results = score(frozen, args.lidar, json.loads(args.reference.read_text()))
    with args.output.open('x') as out:
        json.dump(results, out, indent=2)
