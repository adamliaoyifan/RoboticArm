"""Lease-local physical support. Native faces remain the collision authority."""
from dataclasses import asdict, dataclass
import hashlib
import json
import math
import os

import numpy as np

from luggage_description.operation_ratios import MIN_SUPPORT_RATIO
from luggage_packing.horizontal_contact_support import HorizontalContactSupport, HEIGHT_NUMERIC_EPSILON_M

NATIVE = 'native_horizontal_contact_v1'
CONTINUOUS = 'continuous_plane_contact_v2'


@dataclass(frozen=True)
class SupportThresholds:
    max_predicted_settlement_m: float = .030
    contact_upper_epsilon_m: float = .001
    coplanarity_band_m: float = .010
    max_plane_rms_m: float = .003
    max_plane_tilt_rad: float = math.pi / 180

    def __post_init__(self):
        if (any(type(x) not in (int, float) or not math.isfinite(x) or x < 0
                for x in asdict(self).values()) or self.max_plane_tilt_rad >= math.pi/2):
            raise ValueError('INVALID_SUPPORT_THRESHOLDS')


def support_settings(policy=None, thresholds=None):
    if policy is None:
        policy = os.environ.get('ELFIN_SUPPORT_POLICY', NATIVE)
        if thresholds is None:
            thresholds = json.loads(os.environ.get('ELFIN_SUPPORT_THRESHOLDS', '{}'))
    if thresholds is not None and not isinstance(thresholds, dict):
        raise ValueError('INVALID_SUPPORT_THRESHOLDS')
    if policy == NATIVE and not thresholds:
        return dict(support_policy=NATIVE)
    if policy != CONTINUOUS:
        raise ValueError('INVALID_SUPPORT_POLICY')
    return dict(support_policy=policy, support_thresholds=asdict(SupportThresholds(**(thresholds or {}))))


def support_candidate_id(candidate_id, params):
    """Bind policy, ratio, bearing and lease evidence under the existing plan seal."""
    base = candidate_id.partition('|support=')[0]
    if params == dict(support_policy=NATIVE, min_support_ratio=MIN_SUPPORT_RATIO):
        return base
    fields = dict(params)
    elevation = fields.pop('elevation_evidence_digest', '')
    encoded = json.dumps(fields, sort_keys=True, separators=(',', ':'), allow_nan=False)
    return base + '|support=' + hashlib.sha256(encoded.encode()).hexdigest() + '.' + elevation


def prepared_elevation(candidate_id, params):
    """Authenticate settings against the owner-checked plan before using a fresh lease."""
    pinned = dict(params)
    if params['support_policy'] == CONTINUOUS:
        elevation = candidate_id.rsplit('.', 1)[-1]
        if len(elevation) != 64 or any(c not in '0123456789abcdef' for c in elevation):
            raise ValueError('VERIFIED_ELEVATION_REQUIRED')
        pinned['elevation_evidence_digest'] = elevation
    if candidate_id != support_candidate_id(candidate_id, pinned):
        raise ValueError('PREPARED_SUPPORT_POLICY_MISMATCH')
    return pinned.get('elevation_evidence_digest', '')


def bounded_layers(heights, span):
    """Peel the densest bounded interval, keeping the higher one on ties."""
    heights = np.asarray(heights)
    if not np.isfinite(heights).all() or not math.isfinite(span) or span < 0:
        raise ValueError('INVALID_LAYER_HEIGHTS')
    order = np.argsort(heights, kind='stable')
    groups = []
    while order.size:
        sorted_z = heights[order]
        # Each pointer moves only forward during this pass. No chaining
        # across a step, even when intermediate heights are present.
        left = start = end = 0
        for right, height in enumerate(sorted_z, 1):
            while height > sorted_z[left] + span:
                left += 1
            if right - left >= end - start:
                start, end = left, right
        if end - start == 1:
            groups.extend(order.reshape(-1, 1))
            break
        groups.append(order[start:end].copy())
        order = np.concatenate((order[:start], order[end:]))
    yield from sorted(groups, key=lambda group: heights[group[0]])


@dataclass(frozen=True)
class SupportPatchV2:
    """One validated plane over measured cells of one cargo owner."""
    owner_id: str
    plane_rms_m: float
    mean_var_z_m2: float
    tilt_rad: float
    measured_direction: dict | None
    slope_xy: tuple
    intercept_z_container: float

    def height_container(self, xy):
        return self.intercept_z_container + xy @ self.slope_xy


def fit_components(heights_container, variance, labels, owners, origin, pitch, thresholds):
    """Segment each owner before fitting. No interpolation across holes or steps."""
    from scipy import ndimage
    from luggage_perception.dynamic_top_surface import fit_robust_top_plane
    grid = np.zeros(labels.shape, dtype=np.int32)
    patches = [None]
    for index, (name, direction) in enumerate(owners, 1):
        cells = np.argwhere(labels == index)
        values = heights_container[tuple(cells.T)]
        for group in bounded_layers(values, thresholds.coplanarity_band_m):
            if len(group) < 3:
                continue
            mask = np.zeros(grid.shape, bool)
            mask[tuple(cells[group].T)] = True
            components, _ = ndimage.label(mask)
            for key, region in enumerate(ndimage.find_objects(components), 1):
                if any(s.stop-s.start < 2 for s in region):
                    continue
                ij = np.argwhere(components[region] == key) + [s.start for s in region]
                xy = origin + (ij+.5)*pitch
                z_container = heights_container[tuple(ij.T)]
                mean_var = variance[tuple(ij.T)]
                plane = fit_robust_top_plane(np.column_stack((xy, z_container)),
                                             pitch=pitch, variances=mean_var)
                if plane is None or plane.tilt_rad > thresholds.max_plane_tilt_rad:
                    continue
                slope = -plane.normal_container[:2]/plane.normal_container[2]
                intercept = -plane.offset/plane.normal_container[2]
                residual = z_container - (xy @ slope + intercept)
                # Never attenuate spatial roughness with the temporal sample count.
                squared_error = residual**2 + mean_var
                rms = float(np.sqrt(np.mean(squared_error)))
                if max(rms, plane.plane_rms_m) > thresholds.max_plane_rms_m:
                    continue
                keep = plane.inlier_mask & (squared_error <= thresholds.max_plane_rms_m**2)
                if keep.sum() < 3:
                    continue
                grid[tuple(ij[keep].T)] = len(patches)
                patches.append(SupportPatchV2(name, rms, plane.mean_var_z_m2, plane.tilt_rad,
                                              direction, tuple(slope), float(intercept)))
    return grid, patches


def physical_patches(surface, volume, placed, directions, thresholds, rectangles, z_slack):
    """Encode native faces, including unusable measurements as blocking-only faces."""
    from luggage_perception.dynamic_top_surface import elevation_top_grid
    nx, ny, nz = volume.dimensions_xyz
    pitch = volume.resolution_m
    origin = np.array(volume.origin_container[:2])
    layer = surface['elevation_stats_v1']
    heights, variance = elevation_top_grid(layer, (nx, ny))
    native = np.asarray(surface['surface_z_container'], float)
    occupied = ((np.asarray(surface['state']) == 'occupied')
                & (np.asarray(surface['confidence']) == 'sensor'))
    i, j = np.nonzero(occupied & np.isfinite(heights))
    k = np.minimum(nz-1, np.floor((heights[i, j]-volume.origin_container[2])/pitch).astype(int))
    addresses = (k*ny+j)*nx+i
    sensor = ((np.frombuffer(volume.states, np.uint8)[addresses] == 2)
              & (np.frombuffer(volume.evidence_sources, np.uint8)[addresses] == 1))
    valid = np.zeros_like(occupied)
    valid[i[sensor], j[sensor]] = True
    # Each full cell has at most one owner. Nominal edges clip measured
    # contact below, never the blocking face of its native voxel.
    labels = np.zeros_like(occupied, dtype=int)
    owners = []
    x, y = np.ogrid[:nx, :ny]
    x, y = origin[0]+x*pitch, origin[1]+y*pitch
    for index, item in enumerate(placed, 1):
        lo, hi = item['lower'], item['upper']
        owners.append((item['id'], directions.get(item['id'])))
        match = (valid & (np.abs(native-hi[2]) <= z_slack)
                 & (x+pitch > lo[0]) & (x < hi[0]) & (y+pitch > lo[1]) & (y < hi[1]))
        labels[match] = np.where(labels[match] == 0, index, -1)
    grid, fits = fit_components(heights, variance, labels, owners, origin, pitch, thresholds)
    cells = np.argwhere(grid > 0)
    physical = np.empty(len(cells))
    for idx, fit in enumerate(fits[1:], 1):
        mask = grid[tuple(cells.T)] == idx
        physical[mask] = fit.height_container(origin+(cells[mask]+.5)*pitch)
    layers = np.zeros(len(cells), int)
    for index, group in enumerate(bounded_layers(physical, thresholds.coplanarity_band_m), 1):
        layers[group] = index

    def face(x0, x1, y0, y1, z):
        return dict(lower=[origin[0]+x0*pitch, origin[1]+y0*pitch, z],
                    upper=[origin[0]+x1*pitch, origin[1]+y1*pitch, z],
                    z_container=z, observed=True, authority=volume.source.content_sha256)

    for rect in rectangles(np.where(occupied & (grid == 0), native, None).tolist()):
        yield dict(face(*rect), support_valid=False)
    for (i, j), z, layer_id in zip(cells.tolist(), physical.tolist(), layers.tolist()):
        fit = fits[grid[i, j]]
        item = placed[labels[i, j]-1]
        patch = face(i, i+1, j, j+1, native[i, j])
        patch.update(owner_id=fit.owner_id, source=1, support_valid=True,
                     layer_id=int(layer_id), physical_z_container=z,
                     plane_rms_m=fit.plane_rms_m, mean_var_z_m2=fit.mean_var_z_m2,
                     tilt_rad=fit.tilt_rad, settlement_m=max(0., native[i, j]-z),
                     max_settlement_m=thresholds.max_predicted_settlement_m,
                     elevation_evidence_digest=volume.elevation_evidence_digest)
        if fit.measured_direction:
            patch['measured_direction'] = fit.measured_direction
        for axis in range(2):
            for edge, other, sign in (('lower', 'upper', 1), ('upper', 'lower', -1)):
                if sign*(item[edge][axis]-patch[edge][axis]) > 0:
                    bound = patch[other].copy()
                    bound[axis] = item[edge][axis]
                    yield dict({edge: patch[edge].copy(), other: bound},
                               z_container=native[i, j], authority=volume.source.content_sha256,
                               observed=True, support_valid=False)
                    patch[edge][axis] = item[edge][axis]
        yield patch


class ContinuousPlaneContact(HorizontalContactSupport):
    """One pinned extraction for Python admission and the C++ wire adapter."""

    def __init__(self, surface, *, clearance, patches, thresholds, min_support_ratio):
        super().__init__(surface, clearance=clearance)
        self.thresholds = thresholds
        self.min_support_ratio = min_support_ratio
        self.digest = surface['elevation_evidence_digest']
        if not self.digest or surface['elevation_stats_v1']['evidence_digest'] != self.digest:
            raise ValueError('VERIFIED_ELEVATION_REQUIRED')
        self.floor_z_container = surface['geometry_descriptor']['floor_z']
        self.patches = tuple(patches)
        self._contacts = []
        # Only complete sensor floors can supply known area under a stack.
        # Native occupied faces stay known even when invalid for contact.
        covered = ((np.asarray(surface['state']) == 'occupied')
                   & (np.asarray(surface['confidence']) == 'sensor'))
        for patch in self.patches:
            if (not patch['observed'] or patch.get('predicted')
                    or patch['authority'] != surface['observer_source']['content_sha256']):
                raise ValueError('INVALID_SUPPORT_PROVENANCE')
            if patch['z_container'] == self.floor_z_container:
                if patch.get('source', 1) != 1 or 'physical_z_container' in patch:
                    raise ValueError('INVALID_FLOOR_SUPPORT')
                if not patch.get('floor_only'):
                    bounds = []
                    for axis in (0, 1):
                        origin = self.origin_xy_container[axis]
                        lo = math.floor((patch['lower'][axis]-origin)/self.resolution+1e-9)
                        hi = math.ceil((patch['upper'][axis]-origin)/self.resolution-1e-9)
                        bounds.append(slice(lo, hi))
                    covered[tuple(bounds)] = True
                self._contacts.append(patch)
            elif patch.get('support_valid') is True:
                if (patch['source'] != 1 or patch['elevation_evidence_digest'] != self.digest
                        or patch['plane_rms_m'] > thresholds.max_plane_rms_m
                        or patch['tilt_rad'] > thresholds.max_plane_tilt_rad):
                    raise ValueError('INVALID_PHYSICAL_SUPPORT')
                self._contacts.append(patch)
        if self.model_columns is not None:
            covered |= self.model_columns
        self.unknown_prefix = self._prefix(self.unknown | ~covered)
        self._lower = np.array([p['lower'] for p in self._contacts]).reshape(-1, 3)[:, :2]
        self._upper = np.array([p['upper'] for p in self._contacts]).reshape(-1, 3)[:, :2]

    def _evaluate(self, center, footprint, bottom, min_ratio):
        if min_ratio != self.min_support_ratio or not .6 <= min_ratio <= 1:
            raise ValueError('SUPPORT_RATIO_MISMATCH')
        # Keep the native penetration, unknown and model clearance vetoes.
        result = self._native_checks(center, footprint, bottom, min_ratio)
        result.update(support_model=CONTINUOUS, elevation_evidence_digest=self.digest,
                      physical_flatness='measured_inliers', centre_in_support_polygon=None,
                      centre_support_method='not_evaluated')
        if result['reason'] == 'outside_hull':
            return result
        raised = bottom > HEIGHT_NUMERIC_EPSILON_M
        bottom_z_container = self.floor_z_container + bottom
        half = np.asarray(footprint)/2
        extent = np.minimum(self._upper, center+half) - np.maximum(self._lower, center-half)
        layers = {}
        for i in np.flatnonzero((extent > 1e-12).all(axis=1)):
            patch = self._contacts[i]
            if ('physical_z_container' in patch) != raised:
                continue
            drop = bottom_z_container - patch.get('physical_z_container', self.floor_z_container)
            if raised and (drop > self.thresholds.max_predicted_settlement_m+1e-12
                           or drop < -self.thresholds.contact_upper_epsilon_m-1e-12):
                continue
            layers.setdefault(patch.get('layer_id', 0), []).append(
                (float(extent[i].prod()), patch, max(0., drop)))
        layer = max(sorted(layers), key=lambda k: sum(a for a, _, _ in layers[k]), default=None)
        contact = layers.get(layer, [])
        area = sum(a for a, _, _ in contact)
        ratio = min(1., area/math.prod(footprint))
        result.update(supported_area_m2=area, support_ratio=ratio, layer_id=layer,
                      predicted_settlement_interval_m=[0., 0.])
        if contact and raised:
            result.update(
                physical_z_container=sum(a*p['physical_z_container'] for a, p, _ in contact)/area,
                plane_rms_m=max(p['plane_rms_m'] for _, p, _ in contact),
                tilt_rad=max(p['tilt_rad'] for _, p, _ in contact),
                predicted_settlement_interval_m=[min(d for _, _, d in contact),
                                                 max(d for _, _, d in contact)])
        if raised:
            owners = {p['owner_id']: p.get('measured_direction') for _, p, _ in contact}
            result['support_directions'] = list(owners.values())
        if result['reason'] in ('edge_occupied_overlap', 'unknown_above_floor'):
            return result
        if ratio < min_ratio-1e-9:
            result['reason'] = 'insufficient_support'
        else:
            result.update(reason=None, centre_in_support_polygon=True,
                          centre_support_method='greater_than_half_footprint_area')
        return result

    @staticmethod
    def direction_verdict(support, yaw, carried):
        for prior in support.get('support_directions', ()):
            if not prior or not carried:
                return 'measured_direction_required'
            for direction in (carried, prior):
                if (direction.get('kind') not in ('body_slope', 'wheel_ends')
                        or not -math.pi < direction['yaw_rad'] <= math.pi
                        or not 0 <= direction['uncertainty_rad'] < math.pi/2
                        or not 0 <= direction['confidence'] <= 1):
                    return 'invalid_measured_direction'
            tolerance = carried['uncertainty_rad'] + prior['uncertainty_rad']
            separation = abs(math.remainder(yaw+carried['yaw_rad']-prior['yaw_rad'], 2*math.pi))
            if not (0 <= tolerance < math.pi/2 and math.pi-separation <= tolerance+1e-12):
                return 'stack_direction_mismatch'
        return None
