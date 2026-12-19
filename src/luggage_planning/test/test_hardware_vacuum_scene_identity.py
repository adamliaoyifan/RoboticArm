"""Admission uses the real V2 adapter with no actuator, TF or map process."""
from copy import deepcopy
import importlib.util
from pathlib import Path
from types import SimpleNamespace as NS

from geometry_msgs.msg import TransformStamped
import pytest

from luggage_description.runtime_identity import scene_revision_from_path
from luggage_msgs.msg import SuctionCandidate
from luggage_msgs.srv import VacuumCommandV2
from luggage_perception.hardware_pickup_epoch import HardwarePickupEpoch, PickupEpochLatch
from test_attachment_revision_propagation import _request


def controller():
    path = Path(__file__).parents[1] / "scripts/vacuum_controller_node.py"
    spec = importlib.util.spec_from_file_location("vacuum_controller", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.VacuumControllerNode


@pytest.fixture
def case(tmp_path):
    path = tmp_path / "scene_tf_site_20261210.yaml"
    path.write_bytes((Path(__file__).parents[2] / "luggage_description/config" / path.name).read_bytes())
    revision = scene_revision_from_path(path)
    epoch = HardwarePickupEpoch("00540787-0245-4107-bd05-4c7d0e606204", 2, 900, revision)
    cls = controller()
    node = cls.__new__(cls)
    node._hardware_pickup = True
    node._hardware_epoch = PickupEpochLatch(revision)
    node._hardware_epoch.update(epoch.encode())
    node._scene_path = str(path)
    node._frame_runtime = None
    node._scene_revision = revision
    effects = []
    node._observer_payload_mask = NS(transition=lambda state, *args: effects.append(state) or True)
    node._backend = NS(attach=lambda _: (effects.append("attach") is None, "ok"),
                       detach=lambda _: (effects.append("detach") is None, "ok"))
    node._geometry_policy = None
    node._panel_frame = "suction_contact_frame"
    node._publish_state = node._publish_event = lambda *a: None
    tcp = TransformStamped()
    tcp.header.stamp.nanosec = 2000
    tcp.transform.translation.x = -1.
    tcp.transform.translation.z = 1.107
    tcp.transform.rotation.w = 0.
    tcp.transform.rotation.x = 1.
    node._tf_buffer = NS(lookup_transform=lambda *a: tcp)
    request = _request(revision)
    request.measured_box.suction_candidates = [SuctionCandidate(
        header=request.measured_box.header, instance_id=epoch.identity[0], generation=2)]
    return node, request, effects


def invoke(node, request):
    return node._handle_command_v2(request, VacuumCommandV2.Response())


def test_explicit_scene_without_runtime_allows_one_pair_of_transitions(case):
    node, request, effects = case
    response = invoke(node, request)
    assert response.success and response.has_measured_attachment, response.message
    assert response.measured_grasp.identity.scene_revision == request.scene_revision
    assert effects == [1, "attach", 2]
    request.enable = False
    assert invoke(node, request).success
    assert effects[3:] == [1, "detach", 0]


@pytest.mark.parametrize("fault", ["request", "pose", "launch", "runtime", "empty_runtime",
                                   "changed", "missing", "generation", "missing_epoch", "no_candidates", "empty_box", "foreign_box",
                                   "other_session", "mixed", "old_stamp", "wrong_request_id"])
def test_rejected_before_mask_or_actuator(case, fault):
    node, request, effects = case
    wrong = "0" * 32
    if fault == "request":
        request.scene_revision = wrong
    elif fault == "pose":
        request.box_pose.identity.scene_revision = wrong
    elif fault == "launch":
        node._scene_revision = wrong
    elif fault in ("runtime", "empty_runtime"):
        node._frame_runtime = NS(identity={"scene_revision": wrong if fault == "runtime" else ""})
    elif fault == "changed":
        Path(node._scene_path).write_bytes(b"changed")
    elif fault == "missing":
        node._scene_path = ""
    elif fault == "generation":
        request.generation += 1
    elif fault == "missing_epoch":
        node._hardware_epoch.current = None
    elif fault in ("empty_box", "foreign_box"):
        request.box_id = "" if fault == "empty_box" else "other"
    elif fault == "no_candidates":
        request.measured_box.suction_candidates = []
    elif fault in ("mixed", "other_session"):
        candidates = request.measured_box.suction_candidates
        if fault == "mixed":
            candidates.append(deepcopy(candidates[0]))
        candidates[-1].instance_id = "site-10000000-0000-4000-b000-000000000000-2"
    elif fault == "old_stamp":
        request.measured_box.header.stamp.nanosec = 800
    else:
        request.box_pose.identity.request_id = "different"
    assert not invoke(node, request).success
    assert effects == []


def test_runtime_is_authoritative_without_legacy_file(case):
    node, request, effects = case
    node._scene_path = ""
    node._frame_runtime = NS(identity={"scene_revision": request.scene_revision},
                             admit_request=lambda *a, **kw: object(), authorize_effect=lambda *a: None)
    assert invoke(node, request).success
    assert effects == [1, "attach", 2]


@pytest.mark.parametrize("field", ["generation", "box_id", "scene_revision"])
def test_stale_release_cannot_touch_mask_or_actuator(case, field):
    node, request, effects = case
    assert invoke(node, request).success
    effects.clear()
    request.enable = False
    setattr(request, field, 3 if field == "generation" else "wrong")
    assert not invoke(node, request).success
    assert not effects


@pytest.mark.parametrize("change", ["epoch", "scene"])
def test_switch_during_tool_lookup_refuses_before_pending(case, change):
    node, request, effects = case
    lookup = node._tf_buffer.lookup_transform

    def revoke(*args):
        if change == "epoch":
            node._hardware_epoch.current = None
        else:
            Path(node._scene_path).write_bytes(b"changed")
        return lookup(*args)

    node._tf_buffer.lookup_transform = revoke
    assert not invoke(node, request).success
    assert not effects


def test_session_late_subscribers_and_trigger_share_one_epoch(monkeypatch):
    """Only the identity publisher and local readers run, on private test names."""
    import os
    import time
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from std_srvs.srv import Trigger
    from luggage_perception.hardware_pickup_epoch import TOPIC
    from luggage_perception.ros_hardware_pickup import subscribe_epoch

    script = Path(__file__).parents[1] / "scripts/hardware_pickup_session.py"
    spec = importlib.util.spec_from_file_location("hardware_pickup_session", script)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    scene = Path(__file__).parents[2] / "luggage_description/config/scene_tf_site_20261210.yaml"
    service = "/luggage/next_pickup_arrival"
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    prefix = "/test_pickup_" + str(os.getpid())
    context = Context()
    rclpy.init(context=context, args=["--ros-args", "-p", f"scene_tf_config:={scene}",
                                     "-r", f"{TOPIC}:={prefix}/epoch", "-r", f"{service}:={prefix}/next"])
    executor = SingleThreadedExecutor(context=context)

    def wait_until(predicate):
        deadline = time.monotonic() + 5.
        while not predicate() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.05)
        assert predicate()

    try:
        owner = module.PickupSession(context=context)
        executor.add_node(owner)
        reader = Node("test_epoch_reader", context=context)
        executor.add_node(reader)
        latches = [subscribe_epoch(reader, scene_revision_from_path(scene)) for _ in range(2)]
        first = owner.epoch
        wait_until(lambda: all(latch.current == first for latch in latches))
        client = reader.create_client(Trigger, service)
        wait_until(client.service_is_ready)
        reply = client.call_async(Trigger.Request())
        wait_until(reply.done)
        assert reply.result().success
        arrival = HardwarePickupEpoch.decode(reply.result().message)
        assert arrival.session_uuid == first.session_uuid
        assert arrival.arrival_sequence == first.arrival_sequence + 1 == 2
        wait_until(lambda: all(latch.current == arrival for latch in latches))
    finally:
        for node in executor.get_nodes():
            node.destroy_node()
        executor.shutdown()
        context.shutdown()
