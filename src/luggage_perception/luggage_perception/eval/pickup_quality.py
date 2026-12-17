"""Cross geometry and quality on frozen windows, then verify the public result."""
from collections import Counter
from dataclasses import asdict
from itertools import combinations
import time
from types import SimpleNamespace as Row

import numpy as np
from scipy.spatial.transform import Rotation

from luggage_perception.measured_foam import supported_centers
from luggage_perception.suction_patch_evaluator import SuctionPatchEvaluator
from .pickup_controls import cases
from .pickup_geometry import first_corners, indices, score_polygon
from .pickup_samples import MeasurementRefused, geometry_poses, model_for, spread


def directed(ev, frame, position, quaternion, dimensions, uv, yaw):
    sec, ns = divmod(frame.stamp_ns, 10**9)
    header = Row(frame_id='world', stamp=Row(sec=sec, nanosec=ns))
    pose = Row(position=Row(**dict(zip('xyz', position))),
               orientation=Row(**dict(zip('xyzw', quaternion))))
    detection = Row(id='box', header=header, top_surface_valid=True, height_valid=True,
                    height_source=1, HEIGHT_SOURCE_MEASURED_SUPPORT=1, pose=pose,
                    width=dimensions[0], depth=dimensions[1], height=dimensions[2])
    ctx = ev.directed_quality_context(detection)
    if ctx.domain.stamp_ns != frame.stamp_ns:
        raise ValueError('different acquisition')
    return ctx.evaluate(uv, yaw, deadline=time.monotonic()+2., max_refinements=4)


def first_contact(ev, frame, top, result, polygon):
    if not result.accepted or result.accepted[0].rank != 1:
        raise ValueError((frame.stamp_ns, 'missing rank 1'))
    pick = result.accepted[0]
    box = frame.box(top)
    poses = geometry_poses(frame, top, box)
    answer = directed(ev, frame, box.center_xyz, poses['pick_pose']['quaternion_xyzw'],
                      (box.width, box.depth, box.height), pick.center_uv, 0.)
    if not answer.accepted:
        raise ValueError((frame.stamp_ns, answer.reason))
    matrix = np.reshape(answer.world_from_contact_frame, (4,4))
    np.testing.assert_allclose(matrix[:3,3], pick.center_world, atol=1e-6, rtol=0)
    np.testing.assert_allclose(-matrix[:3,2], pick.normal_world, atol=1e-6, rtol=0)
    pixels = first_corners(frame, result.observed_top_domain, pick, ev.contact_model)
    if not score_polygon(pixels, polygon):
        raise ValueError('outside reference polygon')
    contact = dict(position_m=pick.center_world,
                   quaternion_xyzw=Rotation.from_matrix(matrix[:3,:3]).as_quat())
    return dict(stamp_ns=frame.stamp_ns, **poses, contact_pose=contact,
                candidate=asdict(pick), directed=asdict(answer), corners=pixels)


def production(result):
    return dict(accepted=[asdict(c) for c in result.accepted], rejected=result.rejected,
                reason=result.reason, model=result.model_hash)


class Trace(SuctionPatchEvaluator):
    """Preserve the actual scan order before suppression, including failed windows."""
    def __init__(self, model):
        super().__init__(model, diagnostic_limit=65536)
        self.scanned = []

    def _evaluate_batch(self, hmap, i, j, *args, **kwargs):
        self.scanned.append(np.column_stack((i, j)))
        return super()._evaluate_batch(hmap, i, j, *args, **kwargs)


def cross_scan(frame, ev, centers, models, arrays):
    hmap = ev._directed_acquisition[1]
    domain = ev.copy_output().observed_top_domain
    i, j = centers.T
    mask = supported_centers(domain, ev.contact_model, i, j)
    arrays.update(support=domain.valid_cells, origin=domain.origin_uv, count=hmap.valid_count,
                  median=hmap.median_h, smooth=hmap.smooth_h, label=hmap.plane_label,
                  center=centers, full_support=mask)
    summary = {}
    for policy in ('g4', 'g10'):
        evaluator = SuctionPatchEvaluator(models[policy])
        parts = []
        for start in range(0, len(centers), 48):
            ci, cj = centers[start:start+48].T
            diag = {}
            evaluator._evaluate_batch(hmap, ci, cj, np.zeros(len(ci)), frame.stamp,
                                      'world', 'replay', 1, diagnostics=diag)
            parts.append(diag)
        for key in parts[0]:
            arrays[policy+'_'+key] = np.concatenate([part[key] for part in parts])
        first = arrays[policy+'_first']
        summary[policy] = dict(quality_only=int((first == '').sum()),
                               supported_and_pass=int(((first == '') & mask).sum()),
                               first=Counter(first))
    return summary


def crossed(frame, top, name, models, report, real):
    from .pickup_replay import save
    summaries = {}
    old_uv = None
    for policy in ('g4', 'g10'):
        ev = Trace(models[policy])
        result, timing = frame.evaluate(ev, top)
        report.timings.append(dict(case=name, policy=policy, **timing))
        domain = result.observed_top_domain
        save(report.out / f'{name}-{policy}.json', production(result))
        arrays = dict(support=domain.valid_cells, origin=domain.origin_uv)
        centers = np.vstack(ev.scanned) if ev.scanned else np.empty((0,2), int)
        arrays['scanned'] = centers
        if real:
            if policy == 'g4':
                centers = indices(sorted(result.rejected))
                old_uv = domain.origin_uv + (centers+.5)*domain.cell_size_m
            else:
                mapped = (old_uv-domain.origin_uv)/domain.cell_size_m-.5
                np.testing.assert_allclose(mapped, mapped.round(), atol=1e-6, rtol=0)
                old = mapped.round().astype(int)
                all_cells = np.argwhere(domain.valid_cells)
                supported = all_cells[supported_centers(domain, models[policy], *all_cells.T)]
                previous = set(map(tuple, old))
                added = [ij for ij in supported if tuple(ij) not in previous]
                centers = np.vstack((old, added))
            arrays['old'] = np.arange(len(centers)) < len(old_uv)
        if len(centers):
            summaries[policy] = cross_scan(frame, ev, centers, models, arrays)
            if real:
                for k, (i,j) in enumerate(centers):
                    u, v = domain.origin_uv + (np.array([i,j])+.5)*domain.cell_size_m
                    group = 'old' if arrays['old'][k] else 'added'
                    for quality in ('g4','g10'):
                        first = arrays[quality+'_first'][k]
                        status = first or 'pass' if arrays['full_support'][k] else 'geometry'
                        report.windows.writerow((frame.stamp_ns, f'{policy}-{quality}-{group}',
                                                 f'C{i:03}_{j:03}', u, v, status, k))
        np.savez_compressed(report.out / f'{name}-{policy}.npz', **arrays)
    return summaries, ev, result


def score_control(kind, frame, truth, yaw, ev, result):
    if kind == 'flat':
        if not result.accepted:
            raise ValueError('no candidate on complete face')
        pick = result.accepted[0]
        a = np.deg2rad(truth.gt_yaw_deg)
        rot = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
        d = result.observed_top_domain
        xy = np.array([d.u_axis_world, d.v_axis_world])[:, :2] @ rot
        extent = np.abs(xy).T @ ev.contact_model.footprint_half_xy_m
        offset = np.subtract(pick.center_world[:2], truth.gt_center_xy) @ rot
        if (abs(offset)+extent > np.array(truth.gt_size_wh)/2).any():
            raise ValueError('outside synthetic face')
    elif kind == 'unsealable':
        if result.accepted:
            raise ValueError('accepted unsealable control')
    else:
        d = result.observed_top_domain
        mid = np.r_[truth.gt_center_xy, truth.gt_top_z]
        uv = np.array([d.u_axis_world, d.v_axis_world]) @ mid
        answer = directed(ev, frame, mid-[0,0,.125], (0.,0.,0.,1.),
                          (*truth.gt_size_wh, .25), uv, yaw)
        if answer.accepted != (kind == 'restored'):
            raise ValueError((kind, answer.reason))
        if kind != 'restored' and not answer.reason.startswith(('SUCTION_REJECT_', 'FOOTPRINT_')):
            raise ValueError(('unexpected negative', answer.reason))
        return answer.reason
    return kind


def controls(models, report):
    counts = Counter()
    for name, kind, frame, truth, yaw in cases():
        np.savez_compressed(report.out / f'{name}-input.npz', depth=frame.depth,
                            mask=frame.mask, transform=frame.transform)
        try:
            _, top = frame.fit(require_yaw=False)
        except MeasurementRefused as exc:
            if kind != 'unsealable':
                raise
            report.frame(dict(name=name, kind=kind, rejected=str(exc)))
        else:
            summary, ev, result = crossed(frame, top, name, models, report, False)
            verdict = score_control(kind, frame, truth, yaw, ev, result)
            report.frame(dict(name=name, kind=kind, verdict=verdict, cross=summary))
        counts[kind] += 1
    if counts != dict(flat=40, restored=8, unsealable=30, defect=8, step=20):
        raise ValueError(counts)
    return counts


def quality(root, spec, captures, preview, limits, report):
    from .pickup_replay import canonical, save
    models = {p: model_for(root, p) for p in ('strict','g4','g10')}
    frames = [raw.corrected(preview) for raw in captures]
    rows = []
    expected = {}
    for mode, order in [('forward', range(5)), ('reverse', reversed(range(5))), ('cold', range(5))]:
        ev = Trace(models['g10'])
        for idx in order:
            if mode == 'cold':
                ev = Trace(models['g10'])
            frame = frames[idx]
            component, top = frame.fit()
            result, timing = frame.evaluate(ev, top)
            name = str(frame.stamp_ns)
            report.timings.append(dict(mode=mode, stamp_ns=frame.stamp_ns, **timing))
            if mode == 'forward':
                report.dump(mode, frame, component, top, result)
            row = first_contact(ev, frame, top, result, spec['frames'][idx]['P01_flat_pixels'])
            signature = canonical([row, production(result)])
            if mode == 'forward':
                expected[idx] = signature
                summary, _, checked = crossed(frame, top, name, models, report, True)
                if canonical(production(checked)) != canonical(production(result)):
                    raise ValueError('traced result mismatch')
                strict, _ = frame.evaluate(Trace(models['strict']), top)
                save(report.out / f'{name}-strict.json', production(strict))
                row.update(cross=summary, strict=len(strict.accepted))
                report.frame(row)
                rows.append(row)
            elif expected[idx] != signature:
                raise ValueError(('order disagreement', mode, idx))
    angles = [np.degrees(np.arccos(np.clip(np.dot(a['candidate']['normal_world'],
              b['candidate']['normal_world']), -1., 1.))) for a,b in combinations(rows,2)]
    return dict(orders=3, directed=len(rows), strict=[r['strict'] for r in rows],
                max_normal_deg=max(angles), contact_pose=spread(rows,'contact_pose',limits),
                pick_pose=spread(rows,'pick_pose',limits), controls=controls(models, report))
