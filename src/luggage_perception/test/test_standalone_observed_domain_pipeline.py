"""Exercise the hardware observation boundary using offline depth fixtures."""
from copy import deepcopy
from threading import Lock
from types import SimpleNamespace as NS

import numpy as np
import pytest
from rclpy.serialization import deserialize_message, serialize_message

from luggage_msgs.msg import DetectedLuggage, YoloDetections, SuctionTopDomainV2
from luggage_perception.dynamic_top_surface import estimate_dynamic_top_surface
from luggage_perception.eval.dynamic_suction_renderer import NadirRenderer, make_b1_case
from luggage_perception.hardware_pickup_epoch import HardwarePickupEpoch, PickupEpochLatch
from luggage_perception.instance_depth_component import isolate_depth_component
from luggage_perception.ros_message_adapters import suction_candidate_msg_from_record
from luggage_perception.ros_suction_domain import domain_from_message, require_matching_detection
from luggage_perception.segmenter_ingest import SegmenterIngest
from luggage_perception.suction_patch_evaluator import SuctionPatchEvaluator
from test_rgbd_acquisition_identity import node_type, stamp
from test_suction_patch_evaluator import INTR, make_model


def test_two_acquisitions_then_new_arrival_without_spawner():
    ingest = SegmenterIngest()
    latch = PickupEpochLatch("a" * 32)
    detector_type = node_type("luggage_detector", "LuggageDetector")
    detector = detector_type.__new__(detector_type)
    detector._hardware_epoch = latch
    detector._world_frame = "world"
    detector._frame_lock = Lock()
    detector._frame_seq = 0
    detector._stamp_age_sec = lambda _: .1
    detector._cloud_max_age = 8.
    detector._acquisition_unsettled = lambda _: False
    detector._box_epoch_seen = detector._use_semantic = True
    detector._suitcase_update_timeout = 0
    detector._top_surface_mode = "dynamic"
    detector._publish_observed_suction_domain = True
    detector._publish_diagnostics = lambda *args: None
    outputs = []
    detector._suction_top_domain_pub = NS(publish=outputs.append)
    model = make_model(.18)
    model.identity_hash = "offline-test-model"
    evaluator = SuctionPatchEvaluator(model)
    renderer = NadirRenderer()
    identities = []
    for sequence, seconds in [(1, 12), (1, 13), (2, 15)]:
        if latch.identity[1] != sequence:
            arrival = HardwarePickupEpoch("cd65396c-0550-4f63-82a5-d65ef14b57b2",
                                          sequence, (seconds - 1) * 10**9, latch.scene_revision)
            latch.update(arrival.encode())
            ingest.note_epoch(*latch.identity)
            detector._box_id, detector._box_generation = latch.identity
        acquisition = ingest.assemble(NS(stamp=float(seconds), frame_id="camera"))
        case, _ = make_b1_case(renderer, 0., 0., 0., 3, acquisition.stamp)
        component = isolate_depth_component(case.depth_mm, bbox=case.bbox)
        assert component.ok
        region = np.zeros(case.depth_mm.shape, dtype=bool)
        x0, y0, x1, y1 = case.bbox
        region[y0:y1, x0:x1] = True
        top = estimate_dynamic_top_surface(case.depth_mm, component.mask, INTR, case.mat4,
                                           stamp=case.stamp, frame=case.frame, instance_region=region)
        evaluator.update(case.depth_mm, INTR, case.mat4, top, instance_region=region,
                         stamp=case.stamp, frame_id=case.frame, capture_observed_domain=True,
                         instance_id=acquisition.instance_id, generation=acquisition.generation)
        evaluation = evaluator.copy_output()
        assert evaluation.ok and evaluation.accepted
        detector._last_suction_eval = evaluation
        box = DetectedLuggage(id="detected_box", width=.55, depth=.4, height=.25,
                              height_valid=True, top_surface_valid=True,
                              height_source=DetectedLuggage.HEIGHT_SOURCE_MEASURED_SUPPORT)
        box.header.frame_id = "world"
        box.header.stamp = stamp(seconds * 10**9)
        box.pose.position.x = -1.
        box.pose.position.z = top.top_z - box.height / 2
        box.pose.orientation.w = 1.
        box.suction_candidates = [suction_candidate_msg_from_record(c, box.header.stamp, "world")
                                  for c in evaluation.accepted]
        yolo = YoloDetections(instance_id=acquisition.instance_id, generation=acquisition.generation)
        yolo.header.stamp = box.header.stamp
        yolo.header.frame_id = acquisition.frame_id
        detector._filter_stats = dict(instance_id=yolo.instance_id, generation=yolo.generation,
                                      last_cargo_n_points=int(component.mask.sum()))
        fields = dict(pca_valid=True, pca_reason="ok", pca_source="cloud", pca_confidence=.95,
                      n_cargo_points=int(component.mask.sum()), centroid=(-1., 0., box.pose.position.z))
        support = dict(support_valid=True, support_reason="ok", support_z=top.top_z - box.height,
                       support_confidence=1., support_residual=0., support_side_coverage=1., support_inliers=100)
        frame = detector._make_detection_frame(yolo, NS(header=box.header), fields, box, support)
        assert detector._current_instance(frame)
        detector._publish_suction_top_domain(frame)
        msg = deserialize_message(serialize_message(outputs[-1]), SuctionTopDomainV2)
        assert msg.valid and any(msg.support), msg.reason
        assert detector._pickup_rejection(frame, msg) is None
        domain = domain_from_message(msg)
        require_matching_detection(domain, box, generation=sequence, contact_model_hash=model.identity_hash)
        identities.append((domain.instance_id, domain.generation))
    assert identities[0] == identities[1] == ("site-" + arrival.session_uuid + "-1", 1)
    assert identities[2] == ("site-" + arrival.session_uuid + "-2", 2)
    mixed = deepcopy(box.suction_candidates[0])
    mixed.instance_id = identities[0][0]
    box.suction_candidates.append(mixed)
    with pytest.raises(ValueError, match="identities disagree"):
        require_matching_detection(domain, box, generation=2, contact_model_hash=model.identity_hash)
    assert detector._pickup_rejection(frame, msg) == "DETECT_STALE_INSTANCE"
    detector._publish_suction_top_domain(frame)
    assert not outputs[-1].valid
    box.suction_candidates.pop()
    detector._hardware_epoch = PickupEpochLatch(latch.scene_revision)
    assert detector._pickup_rejection(frame, msg) == "DETECT_STALE_INSTANCE"
