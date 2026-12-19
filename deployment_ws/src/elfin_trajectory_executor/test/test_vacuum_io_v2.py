"""Humble message and fake-CPS boundary tests. No device connections."""
import json
from types import SimpleNamespace
import time

import pytest
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy
from rclpy.serialization import deserialize_message, serialize_message

from luggage_msgs.msg import VacuumIoV2
from elfin_trajectory_executor.trajectory_executor_node import TrajectoryExecutorNode
from elfin_trajectory_executor.vacuum_io import VacuumIoPublisher
from .test_cps_telemetry import Recorder, make_iface


class Publishers:
    def __init__(self):
        self.topics = {}
        self.qos = {}

    def create_publisher(self, message_type, topic, qos):
        self.qos[topic] = qos
        self.topics[topic] = Recorder()
        return self.topics[topic]


def test_writes_cannot_change_readback_or_cross_energize():
    iface = make_iface(monitor_only=False)
    iface.refresh()
    before = iface.vacuum_sample
    assert before.valid
    assert iface.set_do_bit(0, 1)[0]
    assert iface.vacuum_do0 == 0 and iface.vacuum_sample is before
    assert not iface.set_do_bit(1, 1)[0]
    assert iface.set_do_bit(0, 0)[0]
    assert iface.set_do_bit(1, 1)[0]
    assert iface.vacuum_do1 == 0 and iface.vacuum_sample is before
    assert not iface.set_do_bit(0, 1)[0]
    iface.refresh()
    assert iface.vacuum_sample.sequence == before.sequence + 1
    assert iface.vacuum_do1 == 0
    assert iface.vacuum_sample.source_instance == before.source_instance
    assert make_iface().vacuum_sample.source_instance != before.source_instance


@pytest.mark.parametrize("fault", ["bad_bit", "error", "exception"])
def test_acquisition_and_wire_validity(fault):
    iface, node = make_iface(), Publishers()
    publisher = VacuumIoPublisher(node)
    qos = node.qos["/vacuum/io_v2"]
    assert qos.depth == 10
    assert qos.reliability == ReliabilityPolicy.RELIABLE
    assert qos.durability == DurabilityPolicy.VOLATILE
    start = time.time_ns()
    iface.refresh()
    finish = time.time_ns()
    publisher.publish(iface)
    wire = node.topics["/vacuum/io_v2"].msgs
    first = deserialize_message(serialize_message(wire[0]), VacuumIoV2)
    assert first.valid and first.source_instance and not first.reason
    assert start <= first.stamp.sec * 10**9 + first.stamp.nanosec <= finish
    assert (first.di0, first.do0, first.do1) == (0, 0, 0)
    assert json.loads(node.topics["/vacuum/io"].msgs[0].data) == {
        "schema": "elfin_vacuum_io/v1", "source": "box",
        "DI0": 0, "DO0": 0, "DO1": 0, "suction_ok": False,
        "vacuum_on": False, "de_vacuum": False}

    def failed_read(box, bit, result):
        if fault == "exception":
            raise OSError("offline")
        result.append(9 if fault == "bad_bit" else 1)
        return int(fault == "error")

    iface._cps.HRIF_ReadBoxDO = failed_read
    iface.refresh()
    assert not iface.last_io_ok and iface.vacuum_di0 is None
    assert publisher.publish(iface) is None
    second = deserialize_message(serialize_message(wire[1]), VacuumIoV2)
    assert not second.valid and second.reason
    assert second.sequence == first.sequence + 1
    assert second.source_instance == first.source_instance
    assert all(len(node.topics["/vacuum/" + name].msgs) == 1
               for name in ("io", "di0", "do0", "do1"))


@pytest.mark.parametrize("io_ok", [True, False])
def test_acs_failure_still_samples_and_publishes(io_ok):
    iface, node = make_iface(), Publishers()
    iface._cps.HRIF_ReadActPos = iface._cps.HRIF_ReadActJointPos = lambda *args: 1
    if not io_ok:
        iface._cps.HRIF_ReadBoxDI = lambda *args: 1
    executor = SimpleNamespace(_iface=iface, _vacuum_pub=VacuumIoPublisher(node),
                               _publish_fault=lambda: None)
    TrajectoryExecutorNode._publish_joint_states(executor)
    assert not iface.last_acs_ok
    msg, = node.topics["/vacuum/io_v2"].msgs
    assert msg.sequence == 1 and msg.valid == io_ok
    assert bool(node.topics["/vacuum/di0"].msgs) == io_ok


def test_concurrent_motion_poll_cannot_hide_failed_tick():
    iface, node = make_iface(), Publishers()
    publisher = VacuumIoPublisher(node)
    read = iface._cps.HRIF_ReadBoxDI
    iface._cps.HRIF_ReadBoxDI = lambda *args: 1
    tick = iface.refresh()
    iface._cps.HRIF_ReadBoxDI = read
    iface._refresh_positions()
    assert iface.last_io_ok
    assert publisher.publish(iface, tick) is None
    msg, = node.topics["/vacuum/io_v2"].msgs
    assert not msg.valid and msg.sequence == tick.sequence
    assert not node.topics["/vacuum/io"].msgs
