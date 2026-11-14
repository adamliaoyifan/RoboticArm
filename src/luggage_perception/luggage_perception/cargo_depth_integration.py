"""Full measured rays at the G transaction boundary; no ROS or fusion policy.

Points and origin are already expressed in the mapper frame. The sensor adapter
owns acquisition-time TF, modality-specific range filtering and stationary/self
mask admission. Unlike semantic cargo integration, this path has no height crop.
"""
import numpy as np
import time


def apply_depth_update(mapper, update):
    """Validate the complete acquisition before calling the existing ray kernel.

    Namespace deduplication by sensor, not timestamp alone: independent sensors
    can produce measurements at the same time. The key is explicit so retries
    and content fingerprints bind the original acquisition, never query time.
    """
    if update.sensor_modality not in ('rgbd', 'lidar'):
        raise ValueError('depth acquisition requires rgbd or lidar modality')
    if not update.sensor_frame or update.sensor_frame != update.sensor_frame.strip():
        raise ValueError('depth acquisition requires its original source frame')
    stamp = int(update.acquisition_stamp_ns)
    expected_key = (update.sensor_modality, update.sensor_frame, stamp)
    if stamp <= 0 or tuple(update.stamp_key or ()) != expected_key:
        raise ValueError('depth acquisition key must bind sensor and positive stamp')
    if update.minimum_z is not None:
        raise ValueError('semantic minimum_z does not apply to full-depth rays')
    origin = np.asarray(update.origin, dtype=float)
    if origin.shape != (3,) or not np.isfinite(origin).all():
        raise ValueError('depth origin must be finite XYZ in the mapper frame')
    points = np.asarray(update.points, dtype=float)
    if points.ndim != 2 or points.shape[1] != 3:
        raise ValueError('depth points must have shape (N, 3)')
    terminals = update.structure_terminal
    if terminals is not None and update.sensor_modality != 'lidar':
        raise ValueError('calibrated structure labels require LiDAR modality')
    started = time.monotonic()
    finite = np.isfinite(points).all(axis=1)
    if terminals is not None:
        terminals = np.asarray(terminals)
        if terminals.shape != (len(points),) or not np.isin(terminals, (0, 1)).all():
            raise ValueError('STRUCTURE_TERMINALS_INVALID')
        terminals = terminals[finite]
    before = mapper.map_revision
    detail = mapper.integrate_physical_rays(points[finite], origin,
                                           structure_terminal=terminals)
    after = mapper.map_revision
    outcome = dict(ok=after > before, reason_code='' if after > before else 'VIEW_EMPTY',
        n_finite=int(finite.sum()), n_kept=detail['rays'], latency_sec=time.monotonic()-started,
        revision_before=before, revision_after=after,
        observed_points=np.asarray(detail['observed_points'], dtype=float).reshape((-1, 3)),
        depth_detail={key: value for key, value in detail.items() if key != 'observed_points'})
    outcome['sensor_modality'] = update.sensor_modality
    outcome['sensor_frame'] = update.sensor_frame
    return outcome
