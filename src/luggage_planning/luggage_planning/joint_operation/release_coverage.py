"""Measured top-column coverage and pinhole ranking, without ROS or map writes.

All coordinates here are container-absolute or explicitly world qualified.
Projected FOV coverage is a ranking proxy; only actual O columns pass adoption.
"""
import math
import numpy as np
from scipy.spatial.transform import Rotation

from .settlement import DEFAULT_SETTLEMENT_LIMIT_M, settled_observation_window


# User-approved observation gate; not a collision or physical pose certificate.
MAX_RELEASE_TOP_TILT_RAD = 0.1

def release_coverage(surface,container_from_box,dimensions,*,min_observed_ratio=1.,
                     measured_top=None,elevation_stats=None,release_stamp_ns=None,
                     predicted_settlement_interval_m=None,
                     max_predicted_settlement_m=DEFAULT_SETTLEMENT_LIMIT_M):
    if not np.isfinite(min_observed_ratio) or not 0<min_observed_ratio<=1:
        raise ValueError("RELEASE_OBSERVATION_RATIO_REQUIRED")
    rotation=Rotation.from_quat(container_from_box.quaternion_xyzw).as_matrix()
    normal = rotation[:, 2]
    tilt_rad = math.atan2(float(np.linalg.norm(normal[:2])), float(normal[2]))
    # Reject the boundary conservatively despite quaternion round-off.
    if tilt_rad >= MAX_RELEASE_TOP_TILT_RAD or math.isclose(
            tilt_rad, MAX_RELEASE_TOP_TILT_RAD, rel_tol=0., abs_tol=1e-12):
        raise ValueError('OBSERVED_RELEASE_TARGET_MUST_BE_UPRIGHT_IN_CONTAINER')
    width,depth,height=dimensions
    centre = np.asarray(container_from_box.translation)
    top = float(centre[2] + height / 2 * normal[2])
    resolution=surface['resolution_m']
    window = settled_observation_window(predicted_settlement_interval_m, resolution,
                                        max_predicted_settlement_m)
    shifted = window.interval_m[1] > 0
    states=np.asarray(surface['state'])
    nx,ny=states.shape
    x=surface['origin_xy_container'][0]+(np.arange(nx)+.5)*resolution
    y=surface['origin_xy_container'][1]+(np.arange(ny)+.5)*resolution
    xx,yy=np.meshgrid(x,y,indexing='ij')
    # Intersect each vertical map column with the actual rotated top plane.
    # A tilted box must not be tested against a fabricated horizontal surface.
    expected_z = centre[2] + (height / 2 - normal[0] * (xx-centre[0])
                              - normal[1] * (yy-centre[1])) / normal[2]
    points=np.stack((xx,yy,expected_z),axis=-1)
    local=(points-np.asarray(container_from_box.translation))@rotation
    footprint=(abs(local[:,:,0])<=width/2)&(abs(local[:,:,1])<=depth/2)
    observed=np.asarray(surface['surface_z_container'],dtype=float)
    occupied=footprint&(states=='occupied')
    voxel_match=np.isfinite(observed)&window.matches(observed, expected_z)
    if shifted and (not isinstance(elevation_stats, dict) or 'valid' not in elevation_stats
                    or 'confidence' not in surface or type(release_stamp_ns) is not int
                    or release_stamp_ns < 0):
        raise ValueError('POST_RELEASE_ELEVATION_REQUIRED')
    # Measured LiDAR endpoint height (cargo_grid.md): comparison-only against
    # the expected top plane, on columns that already hold the occupied top
    # voxel; it never grants contact. Where a measured height is present it
    # decides the column (np.where, never an OR): a low measured surface must
    # not be passed by a stale one-voxel-high voxel top. Absent (None/NaN)
    # falls back to the voxel-top comparison.
    if elevation_stats is not None:
        from luggage_perception.dynamic_top_surface import elevation_top_grid
        # An invalidated column must not regain support via either fallback.
        mean_z_container, _ = elevation_top_grid(elevation_stats, states.shape)
        matches = occupied & np.isfinite(mean_z_container) & window.matches(mean_z_container, expected_z)
        if shifted:
            stamps = np.asarray(elevation_stats.get('last_stamp_ns'))
            if (stamps.shape != (nx*ny,) or stamps.dtype.kind not in 'iu'
                    or np.shape(surface['confidence']) != states.shape):
                raise ValueError('ELEVATION_GRID_MISMATCH')
            matches &= stamps.reshape(states.shape, order='F') > release_stamp_ns
        if 'confidence' in surface:
            matches &= np.asarray(surface['confidence']) == 'sensor'
    elif measured_top is not None:
        measured=np.asarray(measured_top,dtype=float)
        if measured.shape!=observed.shape:
            raise ValueError('MEASURED_TOP_GRID_SHAPE_MISMATCH')
        measured_present=np.isfinite(measured)
        measured_match=(occupied&measured_present
            &window.matches(measured, expected_z))
        matches=occupied&np.where(measured_present,measured_match,voxel_match)
    else:
        matches=occupied&voxel_match
    # Preserve the tilted footprint and nominal scanner clearance. Only the
    # missing aim points follow the predicted downward translation.
    missing = points[footprint & ~matches]
    highest = float(missing[:, 2].max()) if len(missing) else None
    missing[:, 2] = window.center(missing[:, 2])
    count=int(footprint.sum());matched=int(matches.sum())
    coverage = dict(accepted=count>0 and matched/count>=min_observed_ratio,
        min_observed_ratio=min_observed_ratio,observed_ratio=matched/count if count else 0.,
        expected_columns=count,matched_columns=matched,
        missing_points_container=missing.tolist(),
        expected_top_z_container=top,top_tilt_rad=tilt_rad,
        max_top_tilt_rad=MAX_RELEASE_TOP_TILT_RAD,matched_area_m2=matched*resolution**2,
        state_counts={str(state):int(np.count_nonzero(footprint&(states==state)))
                      for state in np.unique(states[footprint])})
    if predicted_settlement_interval_m is not None:
        coverage.update(nominal_missing_max_z_container=highest,
                        predicted_settlement_interval_m=window.interval_m,
                        midpoint_top_z_container=window.center(top))
    return coverage


def _transform_matrix(transform):
    result = np.eye(4)
    result[:3, :3] = Rotation.from_quat(transform.quaternion_xyzw).as_matrix()
    result[:3, 3] = transform.translation
    return result


def projected_missing_mask_camera(points_container, world_from_container, world_from_camera, intrinsics):
    points = np.asarray(points_container, dtype=float).reshape(-1, 3)
    if not len(points):
        return np.zeros(0, dtype=bool)
    camera_from_container = np.linalg.inv(_transform_matrix(world_from_camera))@_transform_matrix(world_from_container)
    camera = points@camera_from_container[:3, :3].T + camera_from_container[:3, 3]
    z = camera[:, 2]
    u = np.divide(intrinsics.fx*camera[:, 0], z, out=np.full(len(z), -1.), where=z > 0) + intrinsics.cx
    v = np.divide(intrinsics.fy*camera[:, 1], z, out=np.full(len(z), -1.), where=z > 0) + intrinsics.cy
    return (z > 0) & (u >= 0) & (u < intrinsics.width) & (v >= 0) & (v < intrinsics.height)


def projected_missing_mask_lidar(points_container, world_from_container, world_from_lidar,
                                 *, elevation_deg=(-7., 52.), range_m=(0.1, 40.)):
    """Pointwise Mid-360S elevation-cone and range mask; ranking proxy only."""
    points = np.asarray(points_container, dtype=float).reshape(-1, 3)
    if not len(points):
        return np.zeros(0, dtype=bool)
    lidar_from_container = np.linalg.inv(_transform_matrix(world_from_lidar))@_transform_matrix(world_from_container)
    local = points@lidar_from_container[:3, :3].T + lidar_from_container[:3, 3]
    distance = np.linalg.norm(local, axis=1)
    elevation = np.rad2deg(np.arctan2(local[:, 2], np.linalg.norm(local[:, :2], axis=1)))
    return ((elevation >= elevation_deg[0]) & (elevation <= elevation_deg[1])
            & (distance >= range_m[0]) & (distance <= range_m[1]))


def projected_missing_columns(points_container,world_from_container,world_from_camera,intrinsics):
    """Count source-cell centres projected inside the calibrated camera image.

    This does not assume unobserved space is empty or authorize a motion.
    Occlusion and actual sensor success are resolved after a checked view move.
    """
    return int(np.count_nonzero(projected_missing_mask_camera(
        points_container, world_from_container, world_from_camera, intrinsics)))


def projected_missing_columns_lidar(points_container, world_from_container, world_from_lidar,
                                    *, elevation_deg=(-7., 52.), range_m=(0.1, 40.)):
    """Count source-cell centres inside the Mid-360S elevation cone and range."""
    return int(np.count_nonzero(projected_missing_mask_lidar(
        points_container, world_from_container, world_from_lidar,
        elevation_deg=elevation_deg, range_m=range_m)))


def camera_aimed_at_missing(world_camera_position,points_container,world_from_container):
    """Aim a proposed optical +Z axis at the measured missing-footprint centre."""
    from luggage_planning.geometry.container_aim_utils import look_at_quaternion
    from luggage_planning.placement_prior.contracts import Transform
    points=np.asarray(points_container,dtype=float).reshape(-1,3)
    if not len(points):raise ValueError('MISSING_FOOTPRINT_TARGET_REQUIRED')
    centre=world_from_container.compose(Transform(tuple(points.mean(axis=0)),(0.,0.,0.,1.))).translation
    return Transform(tuple(world_camera_position),tuple(look_at_quaternion(world_camera_position,centre)))
