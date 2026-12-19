"""Arrival identity, stale sensor callbacks and simulation revocation."""
from collections import Counter
from dataclasses import replace
import json
from threading import Lock
from types import SimpleNamespace as NS

import pytest
from sensor_msgs.msg import Image

from luggage_msgs.msg import YoloDetections
from luggage_perception.cargo_instance_tracker import CargoInstanceTracker
from luggage_perception.hardware_pickup_epoch import HardwarePickupEpoch, PickupEpochLatch
from luggage_perception.ros_hardware_pickup import pickup_input
from luggage_perception.segmenter_ingest import SegmenterIngest
from test_rgbd_acquisition_identity import BASE, frames, node_type, stamp


FIRST = HardwarePickupEpoch("392460bf-4e96-4ef1-971f-c0770610e087", 1, BASE - 1, "f" * 32)
NEXT = replace(FIRST, arrival_sequence=2, after_ns=BASE + 100)


@pytest.mark.parametrize("field,value", [
    ("schema", "other"), ("session_uuid", "bad"), ("arrival_sequence", 0),
    ("arrival_sequence", True), ("arrival_sequence", 2**32), ("arrival_sequence", "2"),
    ("after_ns", 0), ("after_ns", 3.5), ("scene_revision", ""), ("pose", {}), ("size", []),
])
def test_strict_identity_only_json(field, value):
    data = json.loads(FIRST.encode())
    data[field] = value
    with pytest.raises(ValueError):
        HardwarePickupEpoch.decode(json.dumps(data))


def test_duplicate_and_missing_keys_are_not_accepted():
    for text in ('{"after_ns":1,' + FIRST.encode()[1:], '{}', 'null', '[]', 'invalid'):
        with pytest.raises(ValueError):
            HardwarePickupEpoch.decode(text)


def test_stable_per_arrival_and_delayed_epoch_cannot_roll_back():
    ingest = SegmenterIngest()
    latch = PickupEpochLatch(FIRST.scene_revision)
    assert latch.identity == ("", 0)
    assert not latch.accepts_stamp(stamp(BASE))
    for epoch in (FIRST, NEXT):
        assert latch.update(epoch.encode())
        assert ingest.note_epoch(*latch.identity)
        for offset in (1, 2):
            obs = ingest.assemble(frames(epoch.after_ns + offset)[0])
            assert obs.instance_id == f"site-{epoch.session_uuid}-{epoch.arrival_sequence}"
            assert obs.generation == epoch.arrival_sequence
        assert not latch.update(epoch.encode())
    assert not latch.update(FIRST.encode())
    assert latch.identity == NEXT.identity


@pytest.mark.parametrize("conflict", [replace(NEXT, scene_revision="b"*32),
                                     replace(NEXT, session_uuid="bbcc7f98-ea36-46d2-bc99-e755f8c415c7")])
def test_wrong_scene_or_second_owner_revokes_admission(conflict):
    latch = PickupEpochLatch(FIRST.scene_revision)
    latch.update(FIRST.encode())
    with pytest.raises(ValueError):
        latch.update(conflict.encode())
    assert not latch.update(NEXT.encode())
    assert latch.current is None


def test_wall_clock_alone_does_not_select_hardware_or_disable_spawner_clears():
    callbacks = {}
    node = NS(declare_parameter=lambda name, value: NS(value=value),
              get_parameter=lambda name: NS(value="/luggage/current_box" if name == "current_box_topic" else False),
              create_subscription=lambda kind, topic, callback, *a, **kw: callbacks.update({topic: callback}))
    cls = node_type("semantic_segmenter", "SemanticSegmenterNode")
    segmenter = cls.__new__(cls)
    segmenter._ingest = SegmenterIngest()
    segmenter._event_driven = True
    segmenter._segmenter = NS(temporal_gate=None)
    assert pickup_input(node, segmenter._set_epoch, segmenter._on_current_box, 1) is None
    for box_id, generation in (("sim_box", 7), ("", 8)):
        callbacks["/luggage/current_box"](NS(data=json.dumps(dict(id=box_id, generation=generation))))
        obs = segmenter._ingest.assemble(frames()[0])
        assert (obs.instance_id, obs.generation) == (box_id, generation)


def test_delayed_mask_and_old_generation_record_never_complete_new_join():
    cls = node_type("semantic_point_filter", "SemanticPointFilterNode")
    node = cls.__new__(cls)
    node._hardware_epoch = PickupEpochLatch(FIRST.scene_revision)
    node._hardware_epoch.update(FIRST.encode())
    node._hardware_epoch.update(NEXT.encode())
    node._tracker = CargoInstanceTracker()
    node._tracker.set_epoch(NEXT.arrival_sequence, NEXT.identity[0])
    node._lock = Lock()
    node._counts = Counter()
    node._join_stamps = NS(note_stale_drop=lambda count: None)
    node._depths, node._instances, node._masks, node._mask_identities = {}, {}, {}, {}
    node._buffer_maxlen = 15
    node._max_join_lag_ns = 200_000_000
    node._filter = None
    mask = Image()
    mask.header.stamp = stamp(BASE)
    node._on_mask(mask)
    node._on_instance(mask)
    assert not node._instances and not node._masks
    key = divmod(BASE + 101, 10**9)
    node._depths[key] = node._masks[key] = object()
    record = YoloDetections(instance_id=FIRST.identity[0], generation=1)
    record.header.stamp = stamp(BASE + 101)
    node._on_mask_identity(record)
    assert not node._complete_join_keys()
    assert node._counts["epoch_discard"] == 3
    joined = []
    node._process_joined = lambda *args: joined.append(args[-1])
    record.instance_id, record.generation = NEXT.identity
    node._on_mask_identity(record)
    assert joined[0]["instance_id"] == NEXT.identity[0]
    assert joined[0]["generation"] == 2


def test_detector_discards_delayed_semantic_inputs_before_buffering():
    cls = node_type("luggage_detector", "LuggageDetector")
    detector = cls.__new__(cls)
    detector._hardware_epoch = PickupEpochLatch(FIRST.scene_revision)
    detector._hardware_epoch.update(NEXT.encode())
    detector._box_id, detector._box_generation = NEXT.identity
    image = Image()
    image.header.stamp = stamp(BASE)
    detector._instance_mask_cb(image)
    detector._label_mask_cb(image)
    old = YoloDetections(instance_id=FIRST.identity[0], generation=1)
    old.header.stamp = stamp(BASE + 101)
    assert not detector._current_instance(old)
    detector._yolo_cb(old)


@pytest.mark.parametrize("message", [
    "{}", replace(FIRST, after_ns=BASE + 1).encode(), replace(NEXT, after_ns=FIRST.after_ns).encode(),
])
def test_malformed_or_conflicting_message_revokes_live_epoch(message):
    latch = PickupEpochLatch(FIRST.scene_revision)
    assert latch.update(FIRST.encode())
    with pytest.raises(ValueError):
        latch.update(message)
    assert latch.identity == ("", 0)
    with pytest.raises(ValueError, match="MISSING"):
        latch.require_observation(None, FIRST.identity)


@pytest.mark.parametrize("local", [False, True])
def test_explicit_hardware_launch_binds_all_readers_to_site(local, monkeypatch):
    import runpy
    from pathlib import Path
    import launch_ros.actions
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument, OpaqueFunction
    from launch_ros.utilities import evaluate_parameters, normalize_parameters
    from luggage_description.runtime_identity import scene_revision_from_path

    monkeypatch.setattr(launch_ros.actions, "Node", lambda **kwargs: kwargs)
    src = Path(__file__).parents[2]
    module = runpy.run_path(str(src / "luggage_perception/launch/pick_observe.launch.py"))
    context = LaunchContext()
    context.launch_configurations.update(hardware_pickup="true", pickup_in_process=str(local).lower())
    revision = scene_revision_from_path(src / "luggage_description/config/scene_tf_site_20261210.yaml")
    for action in module["generate_launch_description"]().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
        elif isinstance(action, OpaqueFunction):
            nodes = action.execute(context)
    assert len(nodes) == (1 if local else 4)
    readers = nodes if local else nodes[1:]
    for node in readers:
        params = evaluate_parameters(context, normalize_parameters(node["parameters"]))[-1]
        assert params["hardware_pickup"] is True
        assert params["frame_scene_revision"] == revision
