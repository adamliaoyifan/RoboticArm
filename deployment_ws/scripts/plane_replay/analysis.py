"""Replay incremental updates and compare disjoint subsets of the same recording."""
import json
from time import perf_counter
import numpy as np
from luggage_mapping.lidar_surface import Surface
from decompose import extract

ROI = np.s_[41:94, 27:63]


def summarize(maps, planes):
    labels = maps['labels']
    roi = labels[ROI]
    counts = np.bincount(roi.ravel(), minlength=len(planes)+1)
    largest = int(np.argmax(counts[1:])+1) if np.any(roi) else None
    cells = int(counts[largest]) if largest else 0
    return dict(patches=len(planes), assigned=int((labels>0).sum()),
                measured=int(np.isfinite(maps['height_m']).sum()),
                above_100mm=sum(p['height_m']>.1 for p in planes),
                roi=dict(cells=roi.size, largest_id=largest, largest_cells=cells,
                         fraction=cells/roi.size, observed=int(np.isfinite(maps['height_m'][ROI]).sum())))


def quantiles(samples):
    return dict(zip(('min', 'p50', 'p95', 'max'), np.percentile(samples, [0,50,95,100]).tolist()))


def replay(data, limit, indices, progress=False):
    model = Surface(limit, source='livox', clock='ros', generation='archive')
    updates, checkpoints = [], []
    for k, i in enumerate(indices, start=1):
        first, last = data['offsets'][i:i+2]
        frame = data['xyz'][first:last]
        start = perf_counter()
        accepted = model.update(frame, data['stamps'][i], data['transforms'][i], 'archive')
        updates.append((i, accepted, (perf_counter()-start)*1000))
        if progress and k % 100 == 0 and k < len(indices):
            maps, patches = extract(model.snapshot())
            checkpoints.append(dict(frames=k, stamp_ns=int(data['stamps'][i]),
                                    **summarize(maps, patches)))
    t0 = perf_counter()
    stats = model.snapshot()
    t1 = perf_counter()
    maps, patches = extract(stats)
    t2 = perf_counter()
    maps.update(model.evidence())
    maps['ambiguous'] = maps['rival_ratio'] >= .4
    updates = np.array(updates)
    if int(updates[:,1].sum()) != int(maps['total_count'].sum()):
        raise ValueError('per-frame count mismatch')
    if np.any((maps['labels']>0) & ~np.isfinite(maps['height_m'])):
        raise ValueError('observations missing under plane')
    nonempty = updates[:,1]>0
    result = dict(frames=len(indices), nonempty=int(nonempty.sum()),
                  used=int(updates[:,1].sum()), update_total_ms=float(updates[:,2].sum()),
                  update_nonempty_ms=quantiles(updates[nonempty,2]) if nonempty.any() else None,
                  snapshot_ms=(t1-t0)*1000, extract_ms=(t2-t1)*1000,
                  **summarize(maps, patches))
    return maps, patches, result, checkpoints, updates


def compare(a, b):
    labels_a, labels_b = a['labels'], b['labels']
    selected = []
    for labels in [labels_a, labels_b]:
        local = labels[ROI]
        if not local.any():
            return dict(status='not_evaluated')
        largest = np.argmax(np.bincount(local.ravel())[1:])+1
        selected.append(local == largest)
    left, right = selected
    joint = left & right
    h1, h2 = a['height_m'][ROI], b['height_m'][ROI]
    shared = np.isfinite(h1) & np.isfinite(h2)
    visible_union = int(((left|right) & shared).sum())
    delta = np.abs(h1[joint]-h2[joint])*1000
    return dict(status='ok' if joint.any() else 'not_evaluated',
                shared_observed=int(shared.sum()), shared_union=visible_union,
                shared_iou=float(joint.sum()/visible_union) if visible_union else None,
                intersection=int(joint.sum()), union=int((left|right).sum()),
                iou=float(joint.sum()/(left|right).sum()),
                abs_height_delta_mm=quantiles(delta) if delta.size else None)


def confirm(data, limit, folder, baseline):
    ids = np.arange(len(data['stamps']))
    checks = {}
    for name, indices in [('even',ids[::2]), ('odd',ids[1::2]),
                          ('first_half',ids[:len(ids)//2]), ('second_half',ids[len(ids)//2:]),
                          ('integrated',ids[data['receipt']=='INTEGRATED']),
                          ('reverse',ids[::-1])]:
        if not len(indices):
            checks[name] = dict(status='not_evaluated')
            continue
        maps, _, summary, _, _ = replay(data, limit, indices)
        np.savez_compressed(folder/f'{name}.npz', **maps)
        checks[name] = summary
        if name == 'even':
            even = maps
        if name == 'odd':
            checks['even_odd_roi'] = compare(even, maps)
        if name == 'first_half':
            early = maps
        if name == 'second_half':
            checks['first_second_roi'] = compare(early, maps)
        if name == 'integrated':
            checks['integrated_full_roi'] = compare(maps, baseline)
        if name == 'reverse':
            checks['reverse_same_labels'] = bool(np.array_equal(baseline['labels'], maps['labels']))
    # Same physical XYZ, reverse the storage order of both raster axes.
    grid = np.stack([baseline[k] for k in ('x_m', 'y_m', 'height_m', 'sigma_mm', 'count',
                                           'total_count', 'rival_ratio', 'last_update')])
    flipped, _ = extract(grid[:, ::-1, ::-1].copy())
    restored = flipped['labels'][::-1, ::-1]
    checks['flipped_grid_same_labels'] = bool(np.array_equal(baseline['labels'], restored))
    np.save(folder/'flipped_back.npy', restored)
    checks['trials'] = []
    for _ in range(5):
        t = perf_counter()
        maps, _, summary, _, _ = replay(data, limit, ids)
        summary['wall_ms'] = (perf_counter()-t)*1000
        summary['same_labels'] = bool(np.array_equal(baseline['labels'], maps['labels']))
        checks['trials'].append(summary)
    (folder/'checks.json').write_text(json.dumps(checks, indent=2))
    if not checks['reverse_same_labels'] or not all(r['same_labels'] for r in checks['trials']):
        raise ValueError('ordering or repetition changed labels')
    return checks
