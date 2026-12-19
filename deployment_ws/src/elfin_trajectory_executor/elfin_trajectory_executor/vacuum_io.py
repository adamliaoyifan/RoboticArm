"""
实机代码 (site / real-cell). Not part of the Gazebo simulation stack.
Publish Huayan box DI0 / DO0 / DO1 as /vacuum/* for site bags.

Wiring (control-box general IO unless ``vacuum_io_kind:=end``):

* DI0 = 1 suction confirmed (holding), 0 not holding
* DO0 = 1 vacuum pump on
* DO1 = 1 de-vacuum / release
"""

from __future__ import annotations

from dataclasses import dataclass
import json
from typing import Any, Optional

TOPIC_IO_V2 = "/vacuum/io_v2"
TOPIC_IO = "/vacuum/io"
TOPIC_DI0 = "/vacuum/di0"
TOPIC_DO0 = "/vacuum/do0"
TOPIC_DO1 = "/vacuum/do1"


@dataclass(frozen=True)
class VacuumAcquisition:
    source_instance: str
    sequence: int = 0
    stamp_ns: int = 0
    valid: bool = False
    di0: int = 0
    do0: int = 0
    do1: int = 0
    reason: str = "no acquisition"


def declare_vacuum_io_params(node) -> None:
    node.declare_parameter("vacuum_io_kind", "box")
    node.declare_parameter("vacuum_di_bit", 0)
    node.declare_parameter("vacuum_do0_bit", 0)
    node.declare_parameter("vacuum_do1_bit", 1)


def apply_vacuum_io_params(node, iface) -> None:
    iface.vacuum_io_kind = str(node.get_parameter("vacuum_io_kind").value).strip().lower()
    iface.vacuum_di_bit = int(node.get_parameter("vacuum_di_bit").value)
    iface.vacuum_do0_bit = int(node.get_parameter("vacuum_do0_bit").value)
    iface.vacuum_do1_bit = int(node.get_parameter("vacuum_do1_bit").value)


def snapshot(iface) -> Optional[dict[str, Any]]:
    sample = getattr(iface, "vacuum_sample", None)
    if sample is not None:
        return _legacy_payload(iface, sample.di0, sample.do0, sample.do1) if sample.valid else None
    if not getattr(iface, "last_io_ok", False):
        return None
    di0 = iface.vacuum_di0
    do0 = iface.vacuum_do0
    do1 = iface.vacuum_do1
    if di0 is None or do0 is None or do1 is None:
        return None
    return _legacy_payload(iface, di0, do0, do1)


def _legacy_payload(iface, di0, do0, do1):
    return {
        "schema": "elfin_vacuum_io/v1",
        "source": str(getattr(iface, "vacuum_io_kind", "box")),
        "DI0": int(di0),
        "DO0": int(do0),
        "DO1": int(do1),
        "suction_ok": bool(di0),
        "vacuum_on": bool(do0),
        "de_vacuum": bool(do1),
    }


class VacuumIoPublisher:
    def __init__(self, node) -> None:
        from luggage_msgs.msg import VacuumIoV2
        from std_msgs.msg import Bool, String
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

        self._v2 = node.create_publisher(VacuumIoV2, TOPIC_IO_V2, QoSProfile(
            depth=10, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE))
        self._io = node.create_publisher(String, TOPIC_IO, 10)
        self._di0 = node.create_publisher(Bool, TOPIC_DI0, 10)
        self._do0 = node.create_publisher(Bool, TOPIC_DO0, 10)
        self._do1 = node.create_publisher(Bool, TOPIC_DO1, 10)

    def publish(self, iface, sample: Optional[VacuumAcquisition] = None) -> Optional[dict[str, Any]]:
        from luggage_msgs.msg import VacuumIoV2
        from std_msgs.msg import Bool, String

        if sample is None:
            sample = iface.vacuum_sample
        msg = VacuumIoV2(source_instance=sample.source_instance, sequence=sample.sequence,
                         valid=sample.valid, di0=sample.di0, do0=sample.do0, do1=sample.do1,
                         reason=sample.reason)
        msg.stamp.sec, msg.stamp.nanosec = divmod(sample.stamp_ns, 10**9)
        self._v2.publish(msg)
        if not sample.valid:
            return None
        payload = _legacy_payload(iface, sample.di0, sample.do0, sample.do1)
        self._io.publish(String(data=json.dumps(payload)))
        self._di0.publish(Bool(data=payload["suction_ok"]))
        self._do0.publish(Bool(data=payload["vacuum_on"]))
        self._do1.publish(Bool(data=payload["de_vacuum"]))
        return payload
