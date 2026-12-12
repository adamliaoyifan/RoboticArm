"""Humble-side event acquisition using only paired pixels, FK and measured history."""
from pathlib import Path
import math

import numpy as np

from . import DEPTH


def measured_region(depth_mm):
    """Use a depth discontinuity between the two largest planes in the bench scene."""
    valid = depth_mm > 0
    depths, counts = np.unique(depth_mm[valid], return_counts=True)
    if len(depths) < 2:
        raise ValueError('NO_PICKUP_DEPTH_STEP')
    near, far = sorted(depths[np.argsort(counts)[-2:]])
    if far - near < 30:
        raise ValueError('NO_PICKUP_DEPTH_STEP')
    return valid & (depth_mm < (float(near) + far) / 2)


def _domain(frame, instance_id, generation, transform, region, result, estimated, stamp):
    from ament_index_python.packages import get_package_share_directory
    from luggage_description.suction_contact_model import load_suction_contact_model
    from luggage_msgs.msg import DetectedLuggage
    from luggage_perception.suction_patch_evaluator import SuctionPatchEvaluator

    path = Path(get_package_share_directory('luggage_description')) / 'config/suction_contact_model.yaml'
    evaluator = SuctionPatchEvaluator(load_suction_contact_model(str(path)))
    top = result.box.top
    evaluator.update(frame.depth_mm, frame.camera, transform, top, instance_region=region,
        stamp=stamp, frame_id='world', instance_id=instance_id, generation=generation,
        capture_observed_domain=True, acquisition_stamp_ns=frame.exposure.stamp_ns,
        optical_frame_id=DEPTH, region_source='instance_mask')
    scored = evaluator.copy_output()
    if not scored.accepted or scored.observed_top_domain is None:
        raise ValueError('NO_OBSERVED_GRASP')
    message = DetectedLuggage(id=instance_id, top_surface_valid=True, height_valid=True,
                              height_source=result.height_source)
    message.header.frame_id = 'world'
    message.header.stamp.sec, message.header.stamp.nanosec = divmod(frame.exposure.stamp_ns, 10**9)
    message.width, message.depth, message.height = map(float, estimated.dimensions)
    center = message.pose.position
    center.x, center.y, center.z = map(float, estimated.center)
    message.pose.orientation.z = math.sin(top.yaw / 2)
    message.pose.orientation.w = math.cos(top.yaw / 2)
    domain = evaluator.directed_quality_context(message).domain
    return domain, [candidate.candidate_id for candidate in scored.accepted]


def pickup_receipt(frames, request, *, map_generation, model, world_from_base):
    from luggage_perception.detection_frame_join import ExactStampJoin
    from luggage_perception.dynamic_top_surface import estimate_dynamic_top_surface
    from luggage_perception.geometry_window import StationaryGeometryWindow
    from luggage_perception.instance_depth_component import isolate_depth_component
    from luggage_perception.pickup_window import PickupWindows
    from luggage_perception.platform_free_pipeline import PlatformFreeDetector

    route = request.instance_id, request.generation, map_generation
    windows = PickupWindows()
    status, window = windows.begin(request, route, request.after_stamp_ns)
    if status != 'START':
        raise ValueError(status)
    detector, history = PlatformFreeDetector(), StationaryGeometryWindow()
    join = ExactStampJoin()
    previous = request.after_stamp_ns
    stamps = []
    for frame in frames:
        exp = frame.exposure
        if exp.request_id != request.request_id or exp.map_generation != map_generation:
            raise ValueError('PICKUP_ROUTE_MISMATCH')
        if (exp.stamp_ns <= previous or not window.accepts(*route[:2], frame.rgb_stamp_ns, exp.stamp_ns)
                or frame.rgb.shape != (*frame.depth_mm.shape, 3)):
            raise ValueError('PICKUP_FRAME_MISMATCH')
        join.push_left(frame.rgb_stamp_ns, frame.rgb)
        if join.push_right(exp.stamp_ns, frame.depth_mm) is None:
            raise ValueError('PICKUP_FRAME_MISMATCH')
        previous = exp.stamp_ns
        stamps.append(previous)
        transform = exp.transform(model, world_from_base, DEPTH)
        sec, nsec = divmod(exp.stamp_ns, 10**9)
        stamp = sec + nsec * 1e-9
        region = measured_region(frame.depth_mm)
        component = isolate_depth_component(frame.depth_mm, mask=region)
        if not component.ok:
            raise ValueError(component.reason)
        top = estimate_dynamic_top_surface(frame.depth_mm, component.mask, frame.camera, transform,
            stamp=stamp, frame='world', instance_region=region)
        if top.reason != 'ok':
            raise ValueError(top.reason)
        optical = frame.camera.rays() * (frame.depth_mm[..., None] * .001)
        xyz = optical @ transform[:3, :3].T + transform[:3, 3]
        result = detector.update(xyz[component.mask], xyz[frame.depth_mm > 0], top_surface=top,
                                 stamp_sec=stamp, raw_same_stamp=True, cargo_segmented=True)
        if not result.height_valid:
            continue
        body = result.box
        estimate = history.observe(route[:2], exp.stamp_ns, body.center_xyz, top.yaw,
                                   (body.width, body.depth, body.height))
        domain, candidates = _domain(frame, *route[:2], transform, region, result, estimate, stamp)
        if windows.invalid_reason(route):
            raise ValueError('PICKUP_TIMEOUT')
        receipt = dict(request_id=request.request_id, observation_id=domain.digest(),
            instance_id=domain.instance_id, generation=domain.generation, stamp_ns=domain.stamp_ns,
            map_generation=map_generation, dimensions=domain.box_wdh, center_world=domain.box_xyz_world,
            candidate_ids=candidates, domain_sha256=domain.digest(), acquisition_stamps_ns=stamps,
            support_history=detector.support_history_snapshot(), body_stamps_ns=estimate.stamps_ns)
        windows.finish(receipt)
        return receipt
    raise ValueError('PICKUP_MEASURED_HISTORY_INCOMPLETE')
