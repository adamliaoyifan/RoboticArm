"""Reconstruct the stationary measurement at each archived acquisition cutoff."""
from .archive import one


def replay_history(identity, cutoff, rows, top):
    import numpy as np
    from luggage_perception.geometry_window import StationaryGeometryWindow
    from luggage_perception.top_support_estimator import (
        SupportPlaneEstimate, SupportStabilityFilter, TopSurfaceEstimate, compose_box_geometry,
    )
    window = StationaryGeometryWindow()
    stability = SupportStabilityFilter()
    stamps = [row['stamp_ns'] for row in rows]
    if not stamps or stamps != sorted(set(stamps)) or stamps[-1] != cutoff:
        raise ValueError('MEASUREMENT_CUTOFF_MISMATCH')
    for row in rows:
        history = row['support_history']
        if (row['identity'] != identity or row['frame_id'] != 'world'
                or len(history) != stability.window_size() or not np.isfinite(history).all()):
            raise ValueError('MEASUREMENT_INPUT_MISMATCH')
        if row['stamp_ns'] == cutoff:
            for z in history:
                support = stability.update(SupportPlaneEstimate(support_z=z))
            estimate = TopSurfaceEstimate(center_xy=np.asarray(top['center_xy']),
                **{k: top[k] for k in ('top_z', 'yaw', 'width', 'depth', 'confidence')})
            body = compose_box_geometry(estimate, support)
            if (not body.height_valid or body.center_xyz.tolist() != row['center_xyz']
                    or [body.width, body.depth, body.height] != row['dimensions']
                    or estimate.yaw != row['yaw']):
                raise ValueError('MEASUREMENT_FIT_MISMATCH')
        result = window.observe(tuple(identity), row['stamp_ns'], row['center_xyz'],
                                row['yaw'], row['dimensions'])
        if list(result.stamps_ns) != row['stamps_ns']:
            raise ValueError('MEASUREMENT_HISTORY_MISSING')
    return result


def pickups(inputs, event):
    from luggage_msgs.msg import DetectedLuggage, SuctionTopDomainV2
    from luggage_perception.ros_suction_domain import domain_from_message, require_matching_detection
    from rclpy.serialization import deserialize_message

    history = inputs.lines(event / 'support_inputs/body_history.jsonl')
    picks = []
    for path in sorted((event / 'pickup_records').glob('*/manifest.json')):
        row = inputs.json(path)
        if not row['success']:
            continue
        identity = [row['instance_id'], row['generation']]
        cutoff = row['depth_stamp_ns']
        acquisition = row['suction_input']
        raw = inputs.json(event / 'suction_inputs' / acquisition['case'] / 'record.json')
        if (raw['identity'] != identity or raw['stamp_ns'] != cutoff or raw['frame'] != 'world'
                or cutoff < row['source_lower_bound_ns']):
            raise ValueError('PICKUP_ACQUISITION_MISMATCH')
        selected = [r for r in history if r['identity'] == identity and r['stamp_ns'] <= cutoff]
        estimate = replay_history(identity, cutoff, selected, raw['top'])

        def message(topic, kind):
            record = one((r for r in row['records'] if r['topic'] == topic), 'PICKUP_RECORD')
            if record['stamp_ns'] != cutoff:
                raise ValueError('PICKUP_RECORD_TIME_MISMATCH')
            return deserialize_message(inputs.read(path.parent / record['file'], record['sha256']), kind)

        detection = message('pick', DetectedLuggage)
        domain = domain_from_message(message('top_domain', SuctionTopDomainV2))
        require_matching_detection(domain, detection, generation=identity[1],
                                   contact_model_hash=domain.contact_model_hash)
        if (domain.stamp_ns != cutoff or domain.instance_id != identity[0]
                or domain.box_wdh != estimate.dimensions or domain.box_xyz_world != estimate.center):
            raise ValueError('PICKUP_MEASUREMENT_MISMATCH')
        picks.append(dict(request_id=row['request_id'], observation_id=row['observation_id'],
            identity=identity, stamp_ns=cutoff, history=estimate.stamps_ns,
            center_world=estimate.center, dimensions=estimate.dimensions))
    if not picks or len({p['request_id'] for p in picks}) != len(picks):
        raise ValueError('PICKUP_REQUEST_MISMATCH')
    return dict(measurements=sorted(picks, key=lambda p: p['stamp_ns']))
