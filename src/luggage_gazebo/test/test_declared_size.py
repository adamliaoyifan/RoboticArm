"""Eval-only declared-size fixture: labelled substitution that fails closed."""
import json
import time
from types import SimpleNamespace

import pytest

from luggage_msgs.msg import DetectedLuggage
from luggage_gazebo.declared_size import INPUT_SOURCE, TOPIC, apply_declared_size, declared_receipt


def measured_detection(width=.719, depth=.487, height=.316):
    detection = DetectedLuggage()
    detection.id = 'box'
    detection.width, detection.depth, detection.height = width, depth, height
    detection.height_source = 1
    return detection


def ground_truth(*size):
    return dict(catalog_id='large', command_size=list(size))


def test_declared_size_replaces_only_the_dimensions_and_labels_the_receipt():
    measured = measured_detection()
    declared, receipt = apply_declared_size(measured, ground_truth(.80, .50, .32))
    assert (declared.width, declared.depth, declared.height) == (.80, .50, .32)
    assert declared.id == 'box' and declared.height_source == 1 and declared is not measured
    # The perception input keeps its own measured size.
    assert (measured.width, measured.depth, measured.height) == (.719, .487, .316)
    assert receipt == dict(size_source=INPUT_SOURCE, catalog_id='large',
                           declared_dimensions_wdh=[.80, .50, .32],
                           measured_dimensions_wdh=[.719, .487, .316])


def test_ground_truth_is_a_dedicated_channel():
    assert TOPIC == '/luggage/perception/size_eval/spawned'


@pytest.mark.parametrize('size,reason', [
    ((2.0, .5, .32), 'DECLARED_SIZE_MEASUREMENT_MISMATCH'),
    ((.8, .5, 0.), 'DECLARED_SIZE_INVALID'),
    ((.8, .5, float('nan')), 'DECLARED_SIZE_INVALID'),
])
def test_ground_truth_that_does_not_describe_the_measured_box_fails_closed(size, reason):
    with pytest.raises(ValueError, match=reason):
        apply_declared_size(measured_detection(), ground_truth(*size))


def test_receipt_keeps_the_measured_size_for_audit():
    receipt = declared_receipt(ground_truth(.55, .40, .25), (.495, .353, .247))
    assert receipt['size_source'] == INPUT_SOURCE
    assert receipt['declared_dimensions_wdh'] == [.55, .40, .25]
    assert receipt['measured_dimensions_wdh'] == [.495, .353, .247]


class _Host:
    def __init__(self, begin=1000.):
        self.records = []
        self.cycles = [dict(begin=begin)]

    def record(self, name, raw):
        self.records.append((name, raw))


def test_preparation_swaps_the_size_only_with_a_latched_ground_truth():
    from luggage_gazebo.operation_pickup import ObservedPickupPreparation
    preparation = ObservedPickupPreparation.__new__(ObservedPickupPreparation)
    preparation.host = _Host(begin=1000.)
    # Online path: the observed detection is returned untouched and nothing is recorded.
    preparation.declared_size = None
    online = measured_detection()
    assert preparation._with_declared_size(online) is online and preparation.host.records == []
    # Fixture without a ground truth fails closed instead of planning with a guess.
    preparation.declared_size = SimpleNamespace(payload=None, count=0, received_at=None)
    with pytest.raises(RuntimeError, match='DECLARED_SIZE_GROUND_TRUTH_MISSING'):
        preparation._with_declared_size(measured_detection())
    # The previous cycle's ground truth does not describe the box on the table.
    preparation.declared_size = SimpleNamespace(payload=ground_truth(.55, .40, .25), count=1, received_at=999.9)
    with pytest.raises(RuntimeError, match='DECLARED_SIZE_GROUND_TRUTH_STALE'):
        preparation._with_declared_size(measured_detection())
    assert preparation.host.records == []
    preparation.declared_size = SimpleNamespace(payload=ground_truth(.80, .50, .32), count=3,
                                                received_at=1000.1)
    detection = preparation._with_declared_size(measured_detection())
    assert (detection.width, detection.depth, detection.height) == (.80, .50, .32)
    name, raw = preparation.host.records[-1]
    assert name == 'declared_size.json'
    assert json.loads(raw) == dict(size_source=INPUT_SOURCE, catalog_id='large',
        declared_dimensions_wdh=[.80, .50, .32], measured_dimensions_wdh=[.719, .487, .316],
        ground_truth_messages=3)


def test_driver_fixture_latches_every_ground_truth_message():
    import importlib.util
    from pathlib import Path
    from std_msgs.msg import String
    spec = importlib.util.spec_from_file_location('declared_size_driver_under_test',
        Path(__file__).parents[1] / 'scripts' / 'joint_operation_sim_driver.py')
    driver = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(driver)
    class _Node:
        def __init__(self): self.subscriptions = []
        def create_subscription(self, kind, topic, callback, qos):
            self.subscriptions.append((kind, topic, callback, qos))
    node = _Node()
    fixture = driver.DeclaredSizeFixture(node)
    kind, topic, callback, qos = node.subscriptions[0]
    assert kind is String and topic == TOPIC and qos.durability == qos.durability.TRANSIENT_LOCAL
    assert fixture.payload is None and fixture.count == 0 and fixture.received_at is None
    callback(String(data=json.dumps(ground_truth(.55, .40, .25))))
    first = fixture.received_at
    callback(String(data=json.dumps(ground_truth(.80, .50, .32))))
    assert fixture.count == 2 and fixture.payload['command_size'] == [.80, .50, .32]
    assert first <= fixture.received_at <= time.monotonic()
