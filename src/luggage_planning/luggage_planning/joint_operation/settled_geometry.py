"""Conservative settled-bound proposals from qualified negative observations.

Positive top fits are read-only diagnostics. An explicit spatial
policy or calibration binds whole-cell free evidence in the post-settle
receipt interval. Without one, the retained geometry is unchanged.
The independent slab verifier is mandatory before any proposal is published.
"""
from dataclasses import asdict, dataclass, replace
import hashlib
import itertools
import json
import math

import numpy as np
from scipy.ndimage import minimum_filter
from luggage_description.payload_geometry.phase_geometry import PlacedGeometry
from luggage_description.payload_geometry.transforms import compose_transform, invert_transform
from luggage_packing.cargo_constraints import rotation
from luggage_packing.placement_geometry import boxes_overlap


def _digest(value):
    return hashlib.sha256(json.dumps(value,sort_keys=True,separators=(',', ':'),allow_nan=False).encode()).hexdigest()


# Re-export the legacy class so archived consumers keep the same import path.
from .settlement import DEFAULT_SETTLEMENT_LIMIT_M, settled_observation_window
from .spatial_error_policy import SpatialFreeErrorModel, spatial_source_type


def estimate_settled_top_container(authority, observed, *, min_inlier_ratio=.60,
                                   max_rms_m=.008, max_tilt_rad=.05,
                                   predicted_settlement_interval_m=None,
                                   max_predicted_settlement_m=DEFAULT_SETTLEMENT_LIMIT_M):
    """Describe the measured top at the nominal top centre, without proposing a pose.

    The inlier fraction describes the segmented measurements. Also require
    that much coverage of the entire physical footprint, including blind cells.
    """
    from luggage_perception.dynamic_top_surface import (
        box_top_mask, fit_robust_top_plane, measured_top_samples)

    result = dict(valid=False, reason='', plane_z_at_center_container=None,
                  expected_top_z_container=None, delta_z_m=None, normal_container=None,
                  tilt_rad=None, plane_rms_m=None, inlier_ratio=0., footprint_coverage=0.,
                  mean_var_z_m2=None, source_kind='none', evidence_digest='',
                  snapshot_identity=None)

    def invalid(reason):
        return dict(result, reason=reason)

    if getattr(observed, 'surface', None) is None:
        return invalid('NO_TOP_MEASUREMENTS')
    result['snapshot_identity'] = asdict(observed.source)
    if authority.frame_id != 'container_link':
        return invalid('CONTAINER_ABSOLUTE_AUTHORITY_REQUIRED')
    if not (0 < min_inlier_ratio <= 1 and 0 <= max_rms_m < math.inf
            and 0 <= max_tilt_rad < math.pi/2):
        return invalid('INVALID_SETTLED_TOP_LIMITS')
    dimensions = authority.geometry.nominal_dimensions_wdh
    width, depth, height = dimensions
    axes = rotation(authority.nominal_quaternion_xyzw)
    center = authority.nominal_translation
    top_center_container = np.asarray(center) + axes[:, 2] * height / 2
    result['expected_top_z_container'] = float(top_center_container[2])
    surface = observed.surface.record()
    confirmation = observed.surface.confirmation()
    if ('observer_source' in confirmation
            and confirmation['observer_source'] != result['snapshot_identity']):
        return invalid('CROSS_LAYER_REVISION_MISMATCH')
    if 'elevation_stats_v1' in confirmation:
        result['source_kind'] = 'elevation_stats_v1'
    elif confirmation.get('measured_top_z_container') is not None:
        result['source_kind'] = 'measured_top_z_container'
    else:
        return invalid('NO_TOP_MEASUREMENTS')

    try:
        pitch = float(surface['resolution_m'])
        points, variances = measured_top_samples(surface, confirmation)
        if variances is not None:
            layer = confirmation['elevation_stats_v1']
            if 'observer_source' in confirmation:
                from luggage_mapping.surface import require_elevation_binding
                require_elevation_binding(surface, confirmation, observed.volume)
            result['evidence_digest'] = layer['evidence_digest']
        else:
            # Legacy leases have no elevation digest. Bind the actual finite
            # sensor samples, including their XY coordinates in grid order.
            result['evidence_digest'] = hashlib.sha256(
                points.astype('<f8', copy=False).tobytes()).hexdigest()
        window = settled_observation_window(predicted_settlement_interval_m, pitch,
                                            max_predicted_settlement_m)
        search_center = (*center[:2], window.center(center[2]))
        mask = box_top_mask(points, search_center, axes, dimensions, pitch, z_slack_m=.03)
    except (KeyError, TypeError, ValueError):
        return invalid('INVALID_TOP_EVIDENCE')
    fit = fit_robust_top_plane(points[mask], pitch=pitch,
                               variances=None if variances is None else variances[mask],
                               center_xy_container=top_center_container[:2])
    if fit is None:
        return invalid('NO_DETERMINATE_TOP_PLANE')
    coverage = float(fit.inlier_mask.sum() * pitch**2 / (width * depth))
    result.update(plane_z_at_center_container=fit.plane_z_at_center_container,
                  delta_z_m=fit.plane_z_at_center_container - result['expected_top_z_container'],
                  normal_container=fit.normal_container.tolist(), tilt_rad=fit.tilt_rad,
                  plane_rms_m=fit.plane_rms_m, inlier_ratio=fit.inlier_ratio,
                  footprint_coverage=coverage, mean_var_z_m2=fit.mean_var_z_m2)
    if min(coverage, fit.inlier_ratio) < min_inlier_ratio:
        return invalid('INSUFFICIENT_TOP_INLIERS')
    if fit.total_rms_m > max_rms_m:
        return invalid('TOP_RMS_EXCEEDED')
    if fit.tilt_rad > max_tilt_rad:
        return invalid('TOP_TILT_EXCEEDED')
    return dict(result, valid=True, reason='OK')


@dataclass(frozen=True)
class SettledGeometryResult:
    authority: PlacedGeometry
    qualified: bool
    reason: str
    proof: dict
    spatial_basis: str = 'none'


def _corners(center,dimensions,axes):
    return np.asarray(center)+np.asarray(list(itertools.product((-1.,1.),repeat=3)))*np.asarray(dimensions)/2@np.asarray(axes).T


def _cells_for_box(center,dimensions,axes,origin,resolution,shape):
    extent=np.abs(axes)@(np.asarray(dimensions)/2)
    lower=np.maximum(0,np.floor((center-extent-origin)/resolution).astype(int))
    upper=np.minimum(shape,np.ceil((center+extent-origin)/resolution).astype(int))
    if np.any(upper<=lower):return np.empty((0,3),dtype=int),np.empty((0,3))
    if math.prod(upper-lower)>1_000_000:raise ValueError('SETTLED_QUALIFICATION_CELL_RESOURCE_LIMIT')
    z,y,x=np.indices(tuple((upper-lower)[::-1]));keys=np.column_stack((x.ravel(),y.ravel(),z.ravel()))+lower
    centers=origin+(keys+.5)*resolution
    mask=boxes_overlap(centers,np.full(3,resolution/2+2e-12),center,dimensions,axes)
    return keys[mask],centers[mask]


def _outside_vertices(corners,origin,end):
    """Vertices of the old box outside each grid halfspace, in world axes."""
    vertices=[]
    edges=[(i,j) for i in range(8) for j in range(i+1,8) if (i^j) in (1,2,4)]
    for axis in range(3):
        for bound,sign in ((origin[axis],-1),(end[axis],1)):
            distance=sign*(corners[:,axis]-bound)
            vertices.extend(corners[distance>=0])
            for i,j in edges:
                if distance[i]*distance[j]<0:
                    t=distance[i]/(distance[i]-distance[j]);vertices.append(corners[i]+t*(corners[j]-corners[i]))
    return np.asarray(vertices).reshape(-1,3)


def verify_removed_slabs(previous,candidate,clear,origin,resolution,*,stopped=lambda:False):
    """Independent check: every removed slab intersects only proven-clear cells.

    This does not use the candidate builder's residual-cell bounding algorithm.
    Six overlapping slabs cover old-box minus new-box exactly when axes agree.
    """
    old_p,old_q=previous.collision_pose;new_p,new_q=candidate.collision_pose
    axes=rotation(old_q);new_axes=rotation(new_q)
    if not np.allclose(axes,new_axes,atol=1e-12,rtol=0):return False
    half=np.asarray(previous.geometry.collision_dimensions_wdh)/2
    offset=axes.T@(np.asarray(new_p)-old_p)
    new_half=np.asarray(candidate.geometry.collision_dimensions_wdh)/2
    low,high=offset-new_half,offset+new_half
    if np.any(low < -half-1e-10) or np.any(high > half+1e-10):return False
    shape=np.asarray(clear.shape[::-1]);origin=np.asarray(origin);end=origin+shape*resolution
    for axis in range(3):
        if stopped():return False
        for first,last in ((-half[axis],low[axis]),(high[axis],half[axis])):
            if last-first<=1e-10:continue
            local=np.zeros(3);local[axis]=(first+last)/2
            dimensions=2*half.copy();dimensions[axis]=last-first
            center=np.asarray(old_p)+axes@local
            corners=_corners(center,dimensions,axes)
            if np.any(corners<origin-1e-10) or np.any(corners>end+1e-10):return False
            keys,centers=_cells_for_box(center,dimensions,axes,origin,resolution,shape)
            # Boundary-only contacts do not form removed volume. Use strict SAT.
            positive=boxes_overlap(centers,np.full(3,resolution/2),center,dimensions,axes)
            keys=keys[positive]
            if len(keys) and not clear[keys[:,2],keys[:,1],keys[:,0]].all():return False
    return True


def qualify_settled_geometry(previous,observed,temporal,spatial,*,top_accepted,stopped=lambda:False):
    basis = spatial_source_type(spatial)
    def retained(reason,proof=None):return SettledGeometryResult(previous,False,reason,proof or {},basis)
    if stopped():return retained('SETTLED_QUALIFICATION_STOPPED')
    if previous.geometry.phase!='placed_retained':return retained('PLACED_RETAINED_PHASE_REQUIRED')
    if not top_accepted:return retained('FRESH_TOP_ACCEPTANCE_REQUIRED')
    if spatial is None:return retained('NEGATIVE_OBSERVATION_SPATIAL_ERROR_BOUND')
    if temporal is None or not temporal.qualified:return retained('FRESH_FREE_TEMPORAL_PROOF_REQUIRED')
    if getattr(spatial,'temporal_window_sha256',temporal.window_sha256)!=temporal.window_sha256:
        return retained('SPATIAL_TEMPORAL_WINDOW_MISMATCH')
    if not spatial.admits(observed.source,temporal.receipts):return retained('SPATIAL_CALIBRATION_SOURCE_MISMATCH')
    if previous.frame_id!='container_link':return retained('CONTAINER_ABSOLUTE_AUTHORITY_REQUIRED')
    volume=observed.volume
    authorities=[PlacedGeometry.from_record(json.loads(row)) for row in volume.cargo_geometry_json]
    if previous not in authorities:return retained('SETTLED_AUTHORITY_NOT_IN_CURRENT_SNAPSHOT')
    shape=np.asarray(volume.dimensions_xyz);resolution=volume.resolution_m
    origin=np.asarray(volume.origin_container);clear=np.zeros(tuple(shape[::-1]),dtype=bool)
    raw_free=set(volume.cargo_sensor_free_indices)
    for index in temporal.cleared_indices:
        if not 0<=index<clear.size or not volume.active[index]:return retained('FREE_PROOF_GRID_MISMATCH')
        if not ((volume.states[index],volume.evidence_sources[index])==(1,1) or index in raw_free):
            return retained('FREE_PROOF_CURRENT_EVIDENCE_MISMATCH')
        clear.flat[index]=True
    steps=np.ceil(np.asarray(spatial.error_bound_xyz_m)/resolution).astype(int)
    if np.any(steps>64):return retained('SPATIAL_EROSION_RESOURCE_LIMIT')
    if steps.any():clear=minimum_filter(clear.astype(np.uint8),size=tuple((2*steps+1)[::-1]),mode='constant',cval=0).astype(bool)
    if stopped():return retained('SETTLED_QUALIFICATION_STOPPED')
    center,q=previous.collision_pose;center=np.asarray(center);axes=rotation(q)
    dimensions=np.asarray(previous.geometry.collision_dimensions_wdh);half=dimensions/2
    keys,centers=_cells_for_box(center,dimensions,axes,origin,resolution,shape)
    uncleared=centers[~clear[keys[:,2],keys[:,1],keys[:,0]]] if len(keys) else centers
    residual=[]
    if len(uncleared):
        local=(uncleared-center)@axes;extent=np.abs(axes.T)@np.full(3,resolution/2)
        residual.extend((np.maximum(-half,local-extent).min(axis=0),np.minimum(half,local+extent).max(axis=0)))
    outside=_outside_vertices(_corners(center,dimensions,axes),origin,origin+shape*resolution)
    if len(outside):residual.extend((outside-center)@axes)
    if not residual:return retained('CARGO_ENCLOSURE_CONTRADICTION')
    residual=np.asarray(residual);low=np.maximum(-half,residual.min(axis=0)-1e-10);high=np.minimum(half,residual.max(axis=0)+1e-10)
    if np.any(high-low<=1e-9):return retained('CARGO_ENCLOSURE_CONTRADICTION')
    if np.max(dimensions-(high-low))<=1e-8:return retained('NO_PROVEN_SETTLED_BOUND_REDUCTION')
    new_center=center+axes@((low+high)/2)
    local=compose_transform(*invert_transform(previous.nominal_translation,previous.nominal_quaternion_xyzw),new_center,q)
    proof=dict(settled_stamp_ns=min(r.input_stamp_ns for r in temporal.receipts),schema='settled-negative-space-proof-v1',previous=previous.record(),
        source=asdict(observed.source),temporal_window_sha256=temporal.window_sha256,
        spatial_model=asdict(spatial),origin_container=origin.tolist(),resolution_m=resolution,
        dimensions_xyz=shape.tolist(),qualified_clear_indices=np.flatnonzero(clear.ravel()).tolist(),
        erosion_cells_xyz=steps.tolist(),effective_erosion_xyz_m=(steps*resolution).tolist(),
        spatial_basis=basis,sensor_calibration_verified=basis=='calibrated')
    # EngineeringSpatialBound exposes the bound as a property on its policy.
    # The native proof parser requires it directly under spatial_model.
    proof['spatial_model']['error_bound_xyz_m'] = spatial.error_bound_xyz_m
    # Hash the complete wire proof. The candidate travels separately in
    # update_json and itself contains this digest as its qualification_id.
    proof_id=_digest(proof)
    geometry=replace(previous.geometry,phase='settled',version=previous.geometry.version+1,
        previous_digest=previous.geometry.digest(),collision_dimensions_wdh=tuple(high-low),
        box_from_collision_translation=local[0],box_from_collision_quaternion_xyzw=local[1],
        qualification_id=proof_id,uncertainty_sources=previous.geometry.uncertainty_sources+
            (('settled_negative_space',proof_id),))
    candidate=replace(previous,geometry=geometry)
    if not verify_removed_slabs(previous,candidate,clear,origin,resolution,stopped=stopped):
        return retained('INDEPENDENT_REMOVED_VOLUME_CHECK_FAILED',proof)
    if stopped():return retained('SETTLED_QUALIFICATION_STOPPED',proof)
    return SettledGeometryResult(candidate,True,'QUALIFIED_SETTLED_BOUND',proof,basis)
