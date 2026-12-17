"""Offline G10 replay. Run with packing_review/environment.bash sourced."""
from collections import Counter
import argparse
import csv
from dataclasses import asdict
import hashlib
import inspect
import os
import json
from pathlib import Path
import platform
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
from matplotlib.figure import Figure
import numpy as np
from scipy.ndimage import binary_erosion

from luggage_description.pickup_profile import resolve_pickup_profile
from luggage_perception.dynamic_top_surface import DynamicTopConfig, estimate_dynamic_top_surface
from luggage_perception.instance_depth_component import isolate_depth_component
from luggage_perception.semantic_point_filter import CameraIntrinsics
from luggage_perception.suction_height_map import build_height_map
from luggage_perception.suction_patch_evaluator import SuctionPatchEvaluator

ROOT = Path(__file__).resolve().parents[3]
SOURCE = Path(os.environ.get('G10_FIVE', ROOT / 'docs/status/evidence/orin-pickup-1910'))
OUTPUT = SOURCE.parent / 'orin-g10-surface'
COLORS = dict(ACCEPTED='#008033', PEAK_TO_VALLEY='#c03e40', P95='#ee9222', RMS='#684092',
              ADJACENT_STEP='#009675', MASK_COVERAGE='#262935', VALID_CELLS='#377eb8')


def temporal_metrics(depths, regions, k):
    # Keep an 11x11 neighbourhood inside every frame's labelled region.
    common = binary_erosion(np.logical_and.reduce(regions), structure=np.ones((11, 11)))
    y, x = np.nonzero(common)
    if len(x) < 3:
        raise ValueError('No common interior for plane comparison')
    z = np.asarray(depths, dtype=float)[:, common]
    rays = np.column_stack(((x-k[2])/k[0], (y-k[5])/k[4], np.ones(len(x))))
    points = rays * z.mean(axis=0)[:, None]
    center = points.mean(axis=0)
    normal = np.linalg.eigh(np.cov(points.T))[1][:, 0]
    # Same plane and signed orthogonal distance for both RMS values.
    distance = z * (rays @ normal) - center @ normal
    return dict(interior_pixels=len(x),
                temporal_depth_range_median_mm=np.median(np.ptp(z, axis=0)),
                temporal_depth_range_p95_mm=np.percentile(np.ptp(z, axis=0), 95),
                temporal_normal_rms_mm=np.sqrt(np.mean(distance.var(axis=0))),
                spatial_mean_surface_rms_mm=np.sqrt(np.mean(distance.mean(axis=0)**2)))


def replay(path, model, config, output):
    start = time.monotonic()
    stamp_ns = int(path.stem.split('-')[1])
    with np.load(path) as z:
        depth, mask, mat, k = (z[key] for key in ('depth', 'mask', 'mat', 'K'))
    intr = CameraIntrinsics(fx=k[0], fy=k[4], cx=k[2], cy=k[5],
                            width=depth.shape[1], height=depth.shape[0])
    comp = isolate_depth_component(depth, mask=mask)
    if not comp.ok:
        raise ValueError((path, comp.reason))
    top = estimate_dynamic_top_surface(depth, comp.mask, intr, mat, stamp=stamp_ns/1e9,
                                       frame='world', instance_region=mask, config=config)
    if top.reason != 'ok':
        raise ValueError((path, top.reason))
    evaluator = SuctionPatchEvaluator(model, diagnostic_limit=depth.size)
    timing = {}
    evaluator.update(depth, intr, mat, top, instance_region=mask, stamp=stamp_ns/1e9,
                     frame_id='world', timing=timing)
    result = evaluator.copy_output()
    if not model.measured_foam and (result.accepted or len(result.rejected) != timing['suction_candidates_total']):
        raise ValueError(f'{path}: expected exhaustive rejection diagnostics')
    if model.measured_foam:
        from luggage_perception.measured_foam import measured_top
        top = measured_top(top, depth, mask, intr, mat, model)
    grid = build_height_map(depth, intr, mat, top, instance_region=mask,
                            cell_size_m=model.cell_size_m)
    rows = []
    for cid, reason, metrics in result.rejected:
        i, j = map(int, cid[1:].split('_'))
        u = grid.origin_u + (i + .5)*grid.cell_size_m
        v = grid.origin_v + (j + .5)*grid.cell_size_m
        rows.append(dict(stamp_ns=stamp_ns, candidate_id=cid, i=i, j=j, u_m=u, v_m=v,
                         first_failure=reason.removeprefix('SUCTION_REJECT_'), **metrics))
    for candidate in result.accepted:
        u, v = candidate.center_uv
        rows.append(dict(stamp_ns=stamp_ns, candidate_id=candidate.candidate_id,
                         i=(u-grid.origin_u)/grid.cell_size_m-.5, j=(v-grid.origin_v)/grid.cell_size_m-.5,
                         u_m=u, v_m=v, first_failure="ACCEPTED", rank=candidate.rank,
                         peak_to_valley=candidate.peak_to_valley))
    np.savez_compressed(output / f'grid-{stamp_ns}.npz', **{
        key: getattr(grid, key) for key in (
            'origin_u', 'origin_v', 'cell_size_m', 'normal', 'plane_d', 'u_axis',
            'v_axis', 'median_h', 'smooth_h', 'valid_count', 'plane_label', 'mask_member')})
    info = dict(stamp_ns=stamp_ns, accepted=len(result.accepted), windows=len(rows),
                counts=Counter(r['first_failure'] for r in rows),
                replay_seconds=time.monotonic()-start)
    info.update({k: v for k, v in timing.items() if k.startswith("peak_to_valley_")})
    region = (top.plane_labels > 0) & mask.astype(bool) & (depth > 0) & np.isfinite(depth)
    return grid, rows, info, depth, region, k, mat


def plot_frame(fig, axes, grid, rows, index):
    i, j = np.indices(grid.shape)
    base_z = (grid.u_axis[2]*(grid.origin_u + (i+.5)*grid.cell_size_m)
              + grid.v_axis[2]*(grid.origin_v + (j+.5)*grid.cell_size_m)
              - grid.normal[2]*grid.plane_d)
    height = base_z + grid.normal[2]*grid.median_h
    for axis, field, palette, limits in zip(axes, [height, grid.smooth_h, grid.smooth_h],
                                             ['viridis', 'RdBu_r', 'Greys'],
                                             [None, (-10, 10), (-20, 20)]):
        image = axis.imshow(field.T*1000, origin='lower', cmap=palette,
                            interpolation='nearest', clim=limits, alpha=.16 if axis is axes[2] else 1)
        if axis is not axes[2]:
            fig.colorbar(image, ax=axis, shrink=.78)
        axis.set_autoscale_on(False)
        axis.tick_params(labelsize=8)
    axes[0].set_ylabel(f'Frame {index}  •  v cell')
    for reason, color in COLORS.items():
        selected = [r for r in rows if r['first_failure'] == reason]
        axes[2].scatter([r['i'] for r in selected], [r['j'] for r in selected],
                        color=color, s=6, label=reason.replace('_', ' ').title())


def fingerprint(path):
    return dict(bytes=path.stat().st_size, sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def main(preview=False):
    output = SOURCE.parent/'orin-g10-pv' if preview else OUTPUT
    output.mkdir(exist_ok=True)
    paths = sorted(SOURCE.glob('input-*.npz'))
    if len(paths) != 5:
        raise ValueError('G10 requires the five captured frames')
    yaml = Path(get_package_share_directory('luggage_description'))/'config/suction_contact_model.yaml'
    policy = ROOT/'deployment_ws/config/g10_suction.yaml' if preview else ''
    profile = resolve_pickup_profile(yaml, scene='g10' if preview else 'dynamic',
                                     suction_file=policy, environment='replay')
    model = profile.model
    config = DynamicTopConfig(normal_tol_deg=20.)
    fig = Figure(figsize=(12, 16))
    axes = fig.subplots(len(paths), 3)
    fig.subplots_adjust(top=.93, bottom=.05, hspace=.25, wspace=.23, left=.07, right=.98)
    frames, records, depths, regions = [], [], [], []
    for index, path in enumerate(paths):
        grid, rows, info, depth, region, k, mat = replay(path, model, config, output)
        if index == 0:
            first_k, first_mat = k, mat
        if not np.array_equal(k, first_k) or not np.allclose(mat, first_mat, atol=1e-6, rtol=0):
            raise ValueError('Camera geometry changed between frames')
        frames.append(info)
        records.extend(rows)
        depths.append(depth)
        regions.append(region)
        plot_frame(fig, axes[index], grid, rows, index+1)
    for axis, title in zip(axes[0], ('World Z • cell median (mm)', 'Smoothed plane residual (mm)',
                                     'Window centres • first failure')):
        axis.set_title(title)
    for axis in axes[-1]:
        axis.set_xlabel('u cell')
    fig.legend(*axes[0, 2].get_legend_handles_labels(), loc='upper center', ncol=6)
    fig.savefig(output/'surface.png', dpi=150)
    with (output/'windows.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(dict.fromkeys(k for row in records for k in row)))
        writer.writeheader()
        writer.writerows(records)
    counts = Counter(r['first_failure'] for r in records)
    pv = [r['peak_to_valley']*1000 for r in records if 'peak_to_valley' in r]
    files = paths + [SOURCE/'compare_ids.py', SOURCE/'id-comparison.log', yaml, Path(__file__)]
    if preview:
        files.append(policy)
    files.extend(Path(inspect.getfile(f)) for f in (
        SuctionPatchEvaluator, build_height_map, isolate_depth_component,
        estimate_dynamic_top_surface, resolve_pickup_profile))
    variability = temporal_metrics(depths, regions, first_k)
    summary = dict(stage='offline suction patch evaluation', capture_complete=True,
                   replay_possible=True, missing=[], clock='saved frame stamp_ns, elapsed monotonic',
                   revision=subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=ROOT, text=True).strip(),
                   dirty=bool(subprocess.check_output(['git', 'status', '--porcelain'], cwd=ROOT)),
                   python=platform.python_version(), numpy=np.__version__,
                   inputs={os.path.relpath(f, ROOT): fingerprint(f) for f in files},
                   artifacts={p.name: fingerprint(p) for p in output.glob('*') if p.suffix in ('.png','.csv','.npz')},
                   pickup_profile=profile.as_dict(), model=model.as_dict(), top_config=asdict(config), frames=frames, counts=counts,
                   pv_measured_mm_min_median_max=np.percentile(pv, [0, 50, 100]).tolist() if pv else None,
                   pv_first_failure_mm_min_median_max=(
                       np.percentile(pv, [0, 50, 100]).tolist() if pv and counts['PEAK_TO_VALLEY'] else None),
                   **variability)
    (output/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')
    print(len(records), counts, variability)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--preview', action='store_true', help='Use the local G10 preview limit')
    main(parser.parse_args().preview)
