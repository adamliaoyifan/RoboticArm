"""Read-only, fixed-source diagnostics. No result here can authorize a placement."""
import argparse
from hashlib import sha256
import json
from pathlib import Path

import numpy as np

from g10_planes.elevation.entry_layers import entry_window
from g10_planes.elevation.support.entry_contact import evaluate_entry_contact

from .audit_held import read

NOT_RUN = 'not_evaluated'


class VolumeCounts:
    """Summed volumes count intersecting cells, including fractional box edges.

    R1948 has a partial final slab. A clipped slice alone cannot prove containment.
    """
    def __init__(self, snapshot):
        v = snapshot.volume
        self.source = v.source
        self.origin = np.asarray(v.origin_container)
        self.step = v.resolution_m
        self.shape = v.dimensions_xyz
        self.ceiling = snapshot.surface.record()['ceiling_z_container']
        states = np.frombuffer(v.states, 'u1').reshape(self.shape[::-1])
        # Snapshot normalizes inactive cells to state zero. Preserve the native
        # distinction so outside-hull cells cannot be called observation gaps.
        active = np.asarray(v.active, bool).reshape(states.shape)
        self.raw = np.where(active, states, 3)
        self.prefix = {}
        for code, name in ((0, 'unknown'), (2, 'occupied'), (3, 'inactive')):
            table = np.pad(self.raw == code, ((1, 0),)*3).astype(np.int32)
            for axis in range(3):
                np.cumsum(table, axis=axis, out=table)
            self.prefix[name] = table

    def query(self, centers, extent, *, dz=0.):
        low = centers - extent/2 + (0., 0., dz)
        high = low + extent
        x0 = np.floor((low-self.origin+1e-10) / self.step).astype(int)
        x1 = np.ceil((high-self.origin-1e-10) / self.step).astype(int)
        outside = np.any((x0 < 0) | (x1 > self.shape), axis=1) | (high[:, 2] > self.ceiling+1e-10)
        a, b = [np.clip(x, 0, self.shape) for x in (x0, x1)]
        i, j, k = a.T
        x, y, z = b.T
        counts = {}
        for name, p in self.prefix.items():
            counts[name] = (p[z,y,x]-p[z,j,x]-p[z,y,i]+p[z,j,i]
                            -p[k,y,x]+p[k,j,x]+p[k,y,i]-p[k,j,i])
        blocked = sum(counts.values())
        return dict(**counts, free=np.prod(b-a, axis=1)-blocked, outside=outside,
                    clear=~outside & (blocked == 0))


def verdict(counts, i):
    item = {name: values[i].item() for name, values in counts.items()}
    item['status'] = ('rejected' if item['outside'] or item['inactive'] or item['occupied']
                      else 'missing' if item['unknown'] else 'passed')
    return item


def identity(row):
    """Roles such as 'entrance' and 'best' are labels on the same physical candidate."""
    keys = ('source', 'scene', 'model', 'case_id', 'wdh', 'grid', 'candidate_id',
            'pose', 'yaw_deg', 'center_container', 'bottom_z_container', 'tcp_from_box')
    data = {k: row[k] for k in keys}
    return sha256(json.dumps(data, sort_keys=True, allow_nan=False).encode()).hexdigest()


def inspect_window(snapshot, layers, volume, row):
    if (snapshot.source != layers.source or layers.source != volume.source
            or row['source'] != snapshot.source.content_sha256):
        raise ValueError('STALE_CANDIDATE')
    center = row['center_container']
    extent = row['extent']
    args = dict(center_xy_container=center[:2], footprint=extent[:2],
                bottom_z_container=row['bottom_z_container'])
    window = entry_window(layers, **args)
    proof = evaluate_entry_contact(snapshot, layers, **args, size_wdh=tuple(row['wdh']))
    # Keep the exact candidate-local index for targeted observation. A new scan
    # cannot supply a load envelope or turn a provisional patch into a permit.
    bounds = [list(window.origin_xy_cell), list(window.unknown.shape[::-1])]
    raw = volume.raw
    x, y = window.origin_xy_cell
    h, w = window.unknown.shape
    # No occupied top may also mean that the entire active column was
    # observed free. Such a column is lower, with no reason to request a view.
    unobserved = window.unknown & (columns == 0).any(axis=0)
    z = int(np.floor((args['bottom_z_container'] - volume.origin[2])/volume.step + 1e-8))
    columns = raw[:, y:y+h, x:x+w]
    below = int(np.count_nonzero(columns[:max(z-1, 0)] == 0))
    guard = int(np.count_nonzero(columns[z-1] == 0)) if 0 < z <= len(raw) else None
    return dict(key=identity(row), support=proof, stability=NOT_RUN,
                window=dict(bounds=bounds, areas_m2=window.areas_m2, layers=window.layer_ids,
                            no_occupied_top=int(window.unknown.sum()), unknown=int(unobserved.sum()),
                            above=int(window.above_bottom.sum()),
                            unresolved=int(window.unresolved.sum())),
                below_unknown=below, guard_unknown=guard,
                observation_gaps=[k for k, missing in (
                    ('top', unobserved.any()), ('guard', guard), ('body', row['body']['unknown']),
                    ('release', row['release']['unknown'])) if missing],
                rescan_can_qualify=False, tool=NOT_RUN, withdrawal=NOT_RUN, motion=NOT_RUN,
                execution_permit=False)


def _admission(folder):
    checks = read(folder/'admission.json')
    ref = checks['query']['verdict']
    if set(checks) != {'query', 'manual', 'auto', 'recheck'} or any(
            item['verdict'] != ref for item in checks.values()):
        raise ValueError('ADMISSION_DISAGREEMENT')
    return ref


def raised_report(directory):
    """Read actual optical, admission and native path controls after teardown."""
    controls = read(directory/'unknown.json')
    folder = directory/'raised-carryon'
    previous = _admission(folder)
    outcome = read(folder/'outcome.json')
    audit = read(folder/'audit.json')
    if (not outcome['complete'] or outcome['release_count'] != 1
            or audit['route'] != read(folder/'path.json')['digest']):
        raise ValueError('MISSING_CONTROLLED_ROUTE')
    summary = dict(source=outcome['source'], route=audit['route'], target=previous['target'],
                   model=outcome['model'], support=previous['support'], execution_permit=False)
    examples = {}
    for label in ('below', 'guard', 'body', 'release', 'tool', 'withdraw'):
        trial = controls[label]
        result = _admission(directory/('unknown-'+label))
        proof = result['support']
        if (trial['before']['content_sha256'] != outcome['source']
                or trial['after']['content_sha256'] != proof['source_digest']
                or proof['source_digest'] == outcome['source'] or result['target'] != previous['target']
                or result['reasons'] != trial['reasons'] or result['eligible'] != trial['eligible']
                or result['native']['reason'] != trial['native']):
            raise ValueError('STALE_CONTROL')
        axes = dict(tool=NOT_RUN, withdrawal=NOT_RUN, body=NOT_RUN, release=NOT_RUN,
                    support=proof['verdict'])
        if not set(result['reasons']) <= {'volume_unknown', 'release_envelope_volume_unknown',
                                          'unknown_height', 'support_missing'}:
            raise ValueError('UNEXPECTED_CONTROL_REJECTION')
        if result['volume'].get('volume_checked'):
            reasons = result['reasons']
            axes['body'] = 'missing' if 'volume_unknown' in reasons else 'passed'
            if axes['body'] == 'passed':
                axes['release'] = ('missing' if 'release_envelope_volume_unknown' in reasons else 'passed')
        if label == 'below':
            if (len(trial['checks']) < 3 or not all(c['accepted'] for c in trial['checks'])
                    or not result['eligible'] or proof['guaranteed_m2'] != previous['support']['guaranteed_m2']):
                raise ValueError('UNPROVEN_UNDER_TOP')
            axes.update(tool='passed', withdrawal='passed')
        elif label in ('tool', 'withdraw'):
            if trial['certificate']['accepted'] or trial['reason'] != 'COLLISION' or not trial['contact']:
                raise ValueError('MISSING_SWEEP_REJECTION')
            axes['tool' if label == 'tool' else 'withdrawal'] = 'rejected'
        elif result['eligible']:
            raise ValueError('UNEXPECTED_PLACEMENT')
        examples[label] = dict(xyz=trial['xyz'], source=proof['source_digest'], axes=axes,
                               contact=trial.get('contact'), reasons=result['reasons'],
                               native=trial['native'], hot_s=trial['hot_s'],
                               guaranteed_m2=proof['guaranteed_m2'], execution_permit=False)
    return dict(positive=summary, controls=examples)


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--raised', required=True, type=Path)
    cli.add_argument('--output', required=True, type=Path)
    args = cli.parse_args()
    with args.output.open('x') as stream:
        json.dump(raised_report(args.raised), stream, allow_nan=False)
