"""Independent scoring by clipping the contact polygon against individual cells."""
from functools import lru_cache

import cv2
import numpy as np

from luggage_perception.measured_foam import measured_top, supported_centers
from luggage_perception.suction_patch_evaluator import SuctionPatchEvaluator
from .pickup_samples import model_for

CORNERS = np.array([[-1,-1], [1,-1], [1,1], [-1,1]])


@lru_cache(maxsize=24)
def stencil(half_cells, degrees, phase):
    angle = np.deg2rad(degrees)
    rotation = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
    polygon = (CORNERS @ rotation.T * half_cells + phase).astype(np.float32)
    radius = int(np.ceil(abs(polygon).max())) + 1
    width = radius * 2 + 1
    kernel = np.empty((width, width), np.uint8)
    for i, j in np.ndindex(kernel.shape):
        cell = ((CORNERS+1)/2 + [i-radius, j-radius]).astype(np.float32)
        area, _ = cv2.intersectConvexConvex(polygon, cell)
        kernel[i, j] = area > 1e-7
    return kernel


def reference_map(cells, half_cells, angle, phase):
    kernel = stencil(half_cells, angle, phase)
    return cv2.erode(cells.astype(np.uint8), kernel, borderType=cv2.BORDER_CONSTANT,
                     borderValue=0).astype(bool)


def first_corners(frame, domain, pick, model):
    axes = np.array([domain.u_axis_world, domain.v_axis_world])
    return frame.project((CORNERS * model.footprint_half_xy_m) @ axes + pick.center_world)


def score_polygon(pixels, polygon):
    poly = np.array(polygon, np.float32)
    return all(cv2.pointPolygonTest(poly, tuple(point), False) >= 0 for point in pixels)


def overlay(path, frame, polygon, pixels):
    def outline(points, color):
        vertices = ' '.join(f'{x:.2f},{y:.2f}' for x,y in points)
        return f'<polygon points="{vertices}" fill="none" stroke="{color}"/>'
    rows, cols = frame.mask.shape
    pieces = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {cols} {rows}">']
    for field, color in ((frame.mask, '#555'), (frame.mask & (frame.depth > 0), '#ddd')):
        contours, _ = cv2.findContours(field.astype(np.uint8), cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
        paths = ['M' + ' '.join(f'{x},{y}' for x,y in c[:,0]) + 'Z' for c in contours]
        pieces.append(f'<path fill-rule="evenodd" fill="{color}" d="{" ".join(paths)}"/>')
    pieces.extend([outline(polygon, 'blue'), outline(pixels, 'green'), '</svg>'])
    path.write_text('\n'.join(pieces))


def dense(domain, model):
    half = (model.footprint_half_xy_m[0] + model.boundary_margin_m) / domain.cell_size_m
    return {f'{phase}_{angle}': reference_map(domain.valid_cells, half, angle, phase)
            for phase in (0., .5) for angle in range(0, 90, 15)}


def indices(rows):
    return np.array([[int(x) for x in key[1:].split('_')] for key, *_ in rows])


def geometry(root, spec, captures, preview, limits, report):
    counts = []
    for raw, pin in zip(captures, spec['frames']):
        frame = raw.corrected(preview)
        component, top = frame.fit()
        model = model_for(root, 'g10')
        recovered = measured_top(top, frame.depth, frame.mask, frame.intrinsics, frame.transform, model)
        row = dict(stamp_ns=frame.stamp_ns, instance=int(frame.mask.sum()),
                   measured=int((frame.mask & (frame.depth > 0)).sum()),
                   component=int(component.mask.sum()), patch=int(top.winning_patch_mask.sum()),
                   recovered_patch=int(recovered.winning_patch_mask.sum()))
        grids = {}
        for policy, patch in [('g4', top), ('g10', recovered)]:
            ev = SuctionPatchEvaluator(model_for(root, policy), diagnostic_limit=4096)
            result, timing = frame.evaluate(ev, top)
            report.timings.append(timing)
            report.dump(policy, frame, component, patch, result)
            domain = result.observed_top_domain
            maps = dense(domain, model)
            grids.update({policy + key: grid for key, grid in maps.items()})
            center = maps['0.5_0']
            ii, jj = np.indices(center.shape).reshape(2, -1)
            np.testing.assert_array_equal(supported_centers(domain, model, ii, jj), center.ravel())
            if policy == 'g4':
                old_uv = domain.origin_uv + (indices(result.rejected)+.5)*domain.cell_size_m
            old = (old_uv-domain.origin_uv)/domain.cell_size_m-.5
            np.testing.assert_allclose(old, old.round(), atol=1e-6, rtol=0)
            i, j = old.round().astype(int).T
            inside = (i >= 0) & (i < center.shape[0]) & (j >= 0) & (j < center.shape[1])
            ok = np.zeros(len(old), bool)
            ok[inside] = center[i[inside], j[inside]]
            for pos, (uv, valid) in enumerate(zip(old_uv, ok)):
                report.windows.writerow((frame.stamp_ns, policy, pos, *uv, bool(valid), '{}'))
            row[policy] = dict(support=int(domain.valid_cells.sum()), old_centers=int(ok.sum()),
                               dense={key: int(grid.sum()) for key, grid in maps.items()})
        np.savez_compressed(report.out / f'{frame.stamp_ns}-dense.npz', **grids)
        if not result.accepted:
            raise ValueError('missing full-face candidate')
        for pick in result.accepted:
            idx = np.rint(np.subtract(pick.center_uv,domain.origin_uv)/domain.cell_size_m-.5).astype(int)
            if not center[tuple(idx)]:
                raise ValueError('production contact lacks polygon support')
        pixels = first_corners(frame, domain, result.accepted[0], model)
        polygon = pin['P01_flat_pixels']
        overlay(report.out / f'{frame.stamp_ns}.svg', frame, polygon, pixels)
        row.update(corners=pixels, inside=score_polygon(pixels, polygon))
        report.frame(row)
        if not row['inside']:
            raise ValueError('first contact outside independent annotation')
        counts.append([row[p]['old_centers'] for p in ('g4', 'g10')] + [int(center.sum())])
    return dict(old_recovered_dense=counts, frames=len(counts), poses_per_grid=12)
