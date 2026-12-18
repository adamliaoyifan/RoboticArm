"""Driver-side witness of the perception declared-size fixture: labelled, fails closed."""
import json
import time
from types import SimpleNamespace

import pytest

from luggage_msgs.msg import DetectedLuggage
from luggage_perception.declared_size import INPUT_SOURCE, TOPIC


def detection(*size):
    message = DetectedLuggage()
    message.width, message.depth, message.height = size
    return message


def ground_truth(*size):
    return dict(catalog_id='large', command_size=list(size))


class _Host:
    def __init__(self, begin=1000.):
        self.records = []
        self.cycles = [dict(begin=begin)]

    def record(self, name, raw):
        self.records.append((name, raw))


def witness(payload, received_at, count=1):
    return SimpleNamespace(payload=payload, received_at=received_at, count=count)


def test_witness_records_the_receipt_of_a_declared_detection():
    from luggage_sim_runtime.operation_pickup import ObservedPickupPreparation
    preparation = ObservedPickupPreparation.__new__(ObservedPickupPreparation)
    preparation.host = _Host(begin=1000.)
    # Online path: the observed detection is returned untouched and nothing is recorded.
    preparation.declared_size = None
    online = DetectedLuggage()
    assert preparation._witness_declared_size(online) is online and preparation.host.records == []
    declared = detection(.80, .50, .32)
    preparation.declared_size = witness(ground_truth(.80, .50, .32), 1000.1, count=3)
    assert preparation._witness_declared_size(declared) is declared
    name, raw = preparation.host.records[-1]
    assert name == 'declared_size.json'
    assert json.loads(raw) == dict(size_source=INPUT_SOURCE, catalog_id='large',
        declared_dimensions_wdh=[.80, .50, .32], measured_dimensions_wdh=[.80, .50, .32],
        detection_dimensions_wdh=[.80, .50, .32], ground_truth_messages=3)


def test_witness_refuses_a_detection_that_was_not_declared():
    from luggage_sim_runtime.operation_pickup import ObservedPickupPreparation
    preparation = ObservedPickupPreparation.__new__(ObservedPickupPreparation)
    preparation.host = _Host(begin=1000.)
    # A measured detection means the launch argument never reached perception.
    preparation.declared_size = witness(ground_truth(.80, .50, .32), 1000.1)
    with pytest.raises(ValueError, match='DECLARED_SIZE_NOT_APPLIED'):
        preparation._witness_declared_size(detection(.719, .487, .316))
    # No truth for the current cycle: missing, or left over from the previous box.
    preparation.declared_size = witness(None, None, count=0)
    with pytest.raises(RuntimeError, match='DECLARED_SIZE_GROUND_TRUTH_MISSING'):
        preparation._witness_declared_size(detection(.80, .50, .32))
    preparation.declared_size = witness(ground_truth(.55, .40, .25), 999.9)
    with pytest.raises(RuntimeError, match='DECLARED_SIZE_GROUND_TRUTH_STALE'):
        preparation._witness_declared_size(detection(.55, .40, .25))
    assert preparation.host.records == []


def test_driver_witness_latches_every_ground_truth_message():
    import importlib.util
    from pathlib import Path
    from std_msgs.msg import String
    spec = importlib.util.spec_from_file_location('declared_size_driver_under_test',
        Path(__file__).parents[2] / 'luggage_sim_runtime/scripts' / 'joint_operation_sim_driver.py')
    driver = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(driver)
    class _Node:
        def __init__(self): self.subscriptions = []
        def create_subscription(self, kind, topic, callback, qos):
            self.subscriptions.append((kind, topic, callback, qos))
    node = _Node()
    fixture = driver.DeclaredSizeWitness(node)
    kind, topic, callback, qos = node.subscriptions[0]
    assert kind is String and topic == TOPIC and qos.durability == qos.durability.TRANSIENT_LOCAL
    assert fixture.payload is None and fixture.count == 0 and fixture.received_at is None
    callback(String(data=json.dumps(ground_truth(.55, .40, .25))))
    first = fixture.received_at
    callback(String(data=json.dumps(ground_truth(.80, .50, .32))))
    assert fixture.count == 2 and fixture.payload['command_size'] == [.80, .50, .32]
    assert first <= fixture.received_at <= time.monotonic()
