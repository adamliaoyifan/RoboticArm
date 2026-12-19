"""Humble service, telemetry, observer and attachment-receipt boundaries."""
import importlib.util
import json
from pathlib import Path
import threading
import time
from types import SimpleNamespace
import uuid

import pytest
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.executors import MultiThreadedExecutor
from std_srvs.srv import SetBool

from luggage_description.runtime_identity import scene_revision_from_path
from luggage_msgs.msg import SuctionCandidate, VacuumIoV2
from luggage_msgs.srv import VacuumCommandV2
from luggage_perception.hardware_pickup_epoch import HardwarePickupEpoch
from luggage_planning.attachment.vacuum_backend import (
    EMPTY, HardwareVacuumBackend, VacuumPhase,
)
from test_attachment_revision_propagation import _request
from test_vacuum import FakeVacuumIo

SITE_SCENE = str(Path(__file__).parents[2] / "luggage_description/config/scene_tf_site_20261210.yaml")
SITE_REV = scene_revision_from_path(SITE_SCENE)
EPOCH = HardwarePickupEpoch(str(uuid.UUID(int=2)), 2, 1, SITE_REV)


def script(name):
    path = Path(__file__).parents[1] / "scripts" / (name + ".py")
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class Mask:
    initialized = True

    def __init__(self):
        self.states = []

    def transition(self, state, operation, geometry=None):
        if state == 2:
            assert geometry.geometry_digest
        self.states.append(state)
        return True


@pytest.fixture
def controller(monkeypatch):
    module = script("vacuum_controller_node")
    monkeypatch.setattr(module.tf2_ros, "TransformListener", lambda *a, **k: None)
    prefix = "/test_" + uuid.uuid4().hex
    args = ["--ros-args", "-p", "backend:=hardware",
            "-p", "scene_tf_config:=" + SITE_SCENE,
            "-p", "frame_scene_revision:=" + SITE_REV]
    for topic in ("/elfin/vacuum/set_do0", "/elfin/vacuum/set_do1", "/vacuum/io_v2",
                  "/vacuum/command_v2", "/vacuum/state", "/vacuum/events_json",
                  "/luggage/hardware_pickup_epoch_v1"):
        args.extend(("-r", topic + ":=" + prefix + topic))
    rclpy.init(args=args)
    node = module.VacuumControllerNode()
    node._hardware_epoch.update(EPOCH.encode())
    node._frame_runtime = SimpleNamespace(identity={"scene_revision": SITE_REV},
        admit_request=lambda *a, **k: None, authorize_effect=lambda *a, **k: None)

    def transform(*args):
        tf = TransformStamped()
        tf.header.stamp.sec, tf.header.stamp.nanosec = divmod(time.time_ns(), 10**9)
        tf.transform.translation.x = -1.
        tf.transform.translation.z = 1.107
        tf.transform.rotation.x = 1.
        tf.transform.rotation.w = 0.
        return tf

    node._tf_buffer = SimpleNamespace(lookup_transform=transform)
    node._observer_payload_mask = Mask()
    try:
        yield node
    finally:
        node._tf_node.destroy_node()
        node.destroy_node()
        rclpy.shutdown()


@pytest.fixture
def fake(controller):
    io = FakeVacuumIo(seal_delay=0.)
    controller._backend = HardwareVacuumBackend(io)
    controller.states, controller.events = [], []
    controller._state_pub = SimpleNamespace(publish=controller.states.append)
    controller._diag_pub = SimpleNamespace(publish=lambda msg: controller.events.append(json.loads(msg.data)))
    return io


def request(enable=True):
    req = _request(SITE_REV)
    req.enable = enable
    req.request_id = "attach" if enable else "release"
    req.box_id = EPOCH.identity[0]
    req.generation = EPOCH.arrival_sequence
    req.measured_box.id = EPOCH.identity[0]
    req.measured_box.suction_candidates = [
        SuctionCandidate(header=req.measured_box.header,
                         instance_id=EPOCH.identity[0],
                         generation=EPOCH.arrival_sequence),
    ]
    return req


def command(node, enable=True):
    return node._handle_command_v2(request(enable), VacuumCommandV2.Response())


def test_missing_postseal_tcp_keeps_pending_and_sealed_responsibility(controller, fake):
    first = controller._tf_buffer.lookup_transform

    def lookup(*args):
        controller._tf_buffer.lookup_transform = lambda *args: None
        return first()

    controller._tf_buffer.lookup_transform = lookup
    response = command(controller)
    assert response.success and not response.has_measured_attachment
    assert response.diagnostic.code == "SEALED_ATTACHMENT_MEASUREMENT_UNQUALIFIED"
    assert controller._observer_payload_mask.states == [1]
    controller._follow_tick()
    assert controller._backend.last_attach_record is None
    assert controller.states[-1].attached and controller.states[-1].vacuum_on
    assert controller._observer_payload_mask.states == [1]
    assert len(fake.commands) == 2


def test_release_timeout_then_late_effect_reconciles_once(controller, fake):
    assert command(controller).has_measured_attachment
    original = fake.set_do

    def lost_reply(bit, value):
        if (bit, value) == (1, 0):
            fake.commands.append((bit, value, fake.now()))
            raise TimeoutError("lost response")
        return original(bit, value)

    fake.set_do = lost_reply
    response = command(controller, False)
    assert not response.success and "TRANSPORT_UNCERTAIN" in response.message
    assert controller._backend.last_detach_record is None
    frozen = controller._backend.pending_detach_record
    assert frozen["request_id"] == "release"
    assert controller.states[-1].attached
    mask = controller._observer_payload_mask
    assert mask.states == [1, 2, 1]
    before = list(fake.commands)
    assert not command(controller, False).success
    fake.sleep(0.02)
    assert fake.do1 == 1
    fake.do1 = 0  # The earlier write takes physical effect after the timeout.
    for _ in range(3):
        fake.sleep(0.02)
    controller._follow_tick()
    assert mask.states[-1] == 0 and not controller.states[-1].attached
    assert not controller.states[-1].fail_reason
    assert any(event["event"] == "release_reconciled" for event in controller.events)
    assert controller._backend.last_detach_record is frozen
    controller._tf_buffer.lookup_transform = lambda *a: pytest.fail("repeated release lookup")
    assert command(controller, False).success
    assert controller._backend.last_detach_record is frozen
    assert fake.commands == before


def test_stuck_high_keeps_observer_pending(controller, fake):
    assert command(controller).success
    fake._update_di0 = lambda: setattr(fake, "_di0", 1)
    response = command(controller, False)
    assert not response.success and "VACUUM_RELEASE_TIMEOUT" in response.message
    controller._follow_tick()
    assert controller.states[-1].attached
    assert controller._observer_payload_mask.states == [1, 2, 1]
    assert controller.events[-1]["phase"] == "FAULT_UNCERTAIN"
    assert controller._backend.last_detach_record is None


@pytest.mark.parametrize("lost", [True, False])
def test_diagnostic_and_pending_mask_on_unexpected_loss(controller, fake, lost):
    assert command(controller).success
    fake.t += 0.01
    fake.samples.update(fake.source, fake.sequence + 1, fake.stamp(), lost, (0, 1, 0))
    controller._follow_tick()
    event = controller.events[-1]
    assert event["event"] == "physical" and not event["ok"]
    assert event["physical"] == ("UNSEALED" if lost else "UNKNOWN")
    assert controller.states[-1].attached and controller.states[-1].fail_reason
    assert controller._observer_payload_mask.states == [1, 2, 1]
    assert not command(controller, False).success
    assert len(fake.commands) == 2


def wait_for(predicate):
    deadline = time.monotonic() + 4
    while not predicate():
        assert time.monotonic() < deadline, "local ROS callback timed out"
        time.sleep(.005)


def test_reentrant_ros_io_and_exclusive_command_owner(controller):
    peer = rclpy.create_node("fake_vacuum_executor")
    executor = MultiThreadedExecutor(num_threads=5)
    outputs = [0, 0]
    writes = []
    allow_seal = threading.Event()
    publisher = peer.create_publisher(VacuumIoV2, "/vacuum/io_v2", 10)
    sequence = 0

    def publish():
        nonlocal sequence
        sequence += 1
        msg = VacuumIoV2(source_instance="local-test", sequence=sequence, valid=True,
                         do0=outputs[0], do1=outputs[1],
                         di0=int(outputs[0] and allow_seal.is_set()))
        msg.stamp = peer.get_clock().now().to_msg()
        publisher.publish(msg)

    def write(bit, req, res):
        outputs[bit] = int(req.data)
        writes.append((bit, outputs[bit]))
        res.success = True
        return res

    peer.create_timer(.01, publish)
    peer.create_service(SetBool, "/elfin/vacuum/set_do0", lambda req, res: write(0, req, res))
    peer.create_service(SetBool, "/elfin/vacuum/set_do1", lambda req, res: write(1, req, res))
    client = peer.create_client(VacuumCommandV2, "/vacuum/command_v2")
    executor.add_node(controller)
    executor.add_node(peer)
    spin = threading.Thread(target=executor.spin)
    spin.start()
    try:
        io = controller._backend._io
        wait_for(lambda: io.samples.read().bits == EMPTY)
        assert client.wait_for_service(timeout_sec=2.)
        assert all(c.wait_for_service(timeout_sec=2.) for c in io._clients)
        attach = client.call_async(request())
        wait_for(lambda: len(writes) >= 2)
        assert not io.set_do(0, 0)[0]
        competing = client.call_async(request(False))
        wait_for(competing.done)
        assert competing.result().message == "VACUUM_TRANSACTION_BUSY"
        assert writes == [(1, 0), (0, 1)]
        allow_seal.set()
        wait_for(attach.done)
        assert attach.result().has_measured_attachment, attach.result().message
        release = client.call_async(request(False))
        wait_for(release.done)
        assert release.result().success, release.result().message
        assert writes[2:] == [(0, 0), (1, 1), (1, 0)]
        assert controller._backend.state == VacuumPhase.RELEASED_CONFIRMED
    finally:
        allow_seal.set()
        executor.shutdown()
        spin.join(timeout=3)
        peer.destroy_node()


def test_pick_ports_ignore_legacy_cached_high_on_hardware():
    module = script("hardware_pick_driver")
    subscriptions = {}
    driver = SimpleNamespace(_group=None, _vacuum_state={"attached": True},
        get_parameter=lambda name: SimpleNamespace(value=False),
        create_subscription=lambda cls, topic, cb, *args, **kwargs: subscriptions.update({topic: cb}))
    ports = module.RosPickSessionPorts(driver, driver)
    assert "/vacuum/di0" not in subscriptions
    assert ports.di0() is None
    msg = VacuumIoV2(source_instance="local", sequence=1, valid=True, do0=1, di0=1)
    msg.stamp.sec, msg.stamp.nanosec = divmod(time.time_ns(), 10**9)
    subscriptions["/vacuum/io_v2"](msg)
    assert ports.di0() == 1
    msg.valid = False
    msg.sequence += 1
    subscriptions["/vacuum/io_v2"](msg)
    assert ports.di0() is None


def test_cached_preseal_tf_cannot_qualify_carry(controller, fake):
    cached = controller._tf_buffer.lookup_transform()
    controller._tf_buffer.lookup_transform = lambda *a: cached
    result = command(controller)
    assert result.success and not result.has_measured_attachment
    assert controller._backend.is_attached()
    assert controller._observer_payload_mask.states == [1]


def test_silence_does_not_publish_empty_heartbeat(controller, fake):
    fake.t += .11
    controller._follow_tick()
    assert controller.events[-1]["physical"] == "UNKNOWN"
    assert not controller.states
    assert controller._observer_payload_mask.states == [1]


def test_loss_while_observer_ack_is_in_flight(controller, fake):
    mask = controller._observer_payload_mask
    transition = mask.transition

    def lose_feedback(state, operation, geometry=None):
        if state == 2:
            fake.t += .11
        return transition(state, operation, geometry)

    mask.transition = lose_feedback
    result = command(controller)
    assert not result.success and not result.has_measured_attachment
    assert not result.diagnostic.accepted
    assert controller._backend.is_attached()
    assert mask.states == [1, 2, 1]
