"""Conservative settled-bound proposals from qualified negative observations.

No pose fitting or implicit sensor error is performed. An explicit spatial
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
from .spatial_error_policy import SpatialFreeErrorModel, spatial_source_type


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
    proof['candidate']=candidate.record()
    return SettledGeometryResult(candidate,True,'QUALIFIED_SETTLED_BOUND',proof,basis)
