#!/usr/bin/env python3
"""Measured vacuum commands for hardware and a state-only stub.

Only an explicit hardware backend owns DO0/DO1 and monitors DI0. Plan-only
pickup uses the same scene and arrival checks with the stub.
"""

import json
import threading
import time

import rclpy
import tf2_ros
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import SetBool

from luggage_msgs.msg import VacuumIoV2, VacuumState
from luggage_msgs.srv import VacuumCommand, VacuumCommandV2

from luggage_planning.pick.current_box_payload import identity_from_current_box_payload
from luggage_planning.attachment.vacuum_backend import (
    EMPTY,
    HardwareVacuumBackend,
    VacuumPhase,
    VacuumSamples,
    StubVacuumBackend,
)

WORLD = "world"


class ExecutorVacuumIo:
    """Hardware ROS transport. Reception is independent of actuator ownership."""

    def __init__(self, node, group, do0_service, do1_service, transaction):
        from luggage_planning.attachment.attachment_frame_adapters import update_vacuum_samples

        self.samples = VacuumSamples()
        self._transaction = transaction
        self._clients = [node.create_client(SetBool, name, callback_group=group)
                         for name in (do0_service, do1_service)]
        node.create_subscription(
            VacuumIoV2, "/vacuum/io_v2", lambda msg: update_vacuum_samples(self.samples, msg),
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.VOLATILE), callback_group=group)

    now = staticmethod(time.monotonic)
    sleep = staticmethod(time.sleep)

    def set_do(self, bit, value):
        # Re-enter only from the current attach/detach callback. Never queue
        # a competing command to run against a later payload.
        if not self._transaction.acquire(blocking=False):
            return False, "VACUUM_TRANSACTION_BUSY"
        try:
            client = self._clients[bit]
            if not client.service_is_ready():
                return False, "vacuum DO service unavailable"
            event = threading.Event()
            future = client.call_async(SetBool.Request(data=bool(value)))
            future.add_done_callback(lambda _: event.set())
            if not event.wait(0.25):
                raise TimeoutError("vacuum DO call timeout")
            response = future.result()
            if response is None:
                raise OSError("vacuum DO missing response")
            if not response.success:
                return False, response.message
            return True, ""
        finally:
            self._transaction.release()


class VacuumControllerNode(Node):

    def __init__(self):
        super().__init__("vacuum_controller")
        group = ReentrantCallbackGroup()

        backend_name = self.declare_parameter("backend", "stub").value
        if backend_name not in ("stub", "hardware"):
            raise ValueError(f"Unsupported vacuum backend {backend_name!r}. Expected stub or hardware.")

        from luggage_planning.attachment.attachment_geometry_policy import load_attachment_geometry_policy
        geometry_path = self.declare_parameter('attachment_geometry_config', '').value
        self._geometry_policy = load_attachment_geometry_policy(geometry_path)
        self.declare_parameter("panel_frame", "suction_contact_frame")
        self.declare_parameter("follow_rate_hz", 30.0)
        self.declare_parameter("do0_service", "/elfin/vacuum/set_do0")
        self.declare_parameter("do1_service", "/elfin/vacuum/set_do1")
        self.declare_parameter("seal_timeout_sec", 8.0)
        self.declare_parameter("seal_poll_sec", 0.01)
        self.declare_parameter("release_timeout_sec", 1.0)
        self.declare_parameter("blowoff_hold_sec", 0.1)

        self._panel_frame = str(self.get_parameter("panel_frame").value)
        self._tf_buffer = tf2_ros.Buffer()
        # Humble TransformListener(spin_thread=True) add_node()s this node.
        # A sidecar keeps /tf off the command executor.
        # use_global_arguments=False: launch -r __node:=... must not rename
        # this sidecar, or ros2 node list reports a duplicate name.
        self._tf_node = Node(
            "vacuum_controller_tf", use_global_arguments=False)
        self._tf_listener = tf2_ros.TransformListener(
            self._tf_buffer, self._tf_node, spin_thread=True)

        self._scene_path = self.declare_parameter("scene_tf_config", "").value
        self._scene_revision = self.declare_parameter("frame_scene_revision", "").value
        self._hardware_pickup = self.declare_parameter("hardware_pickup", False).value or backend_name == "hardware"
        self._identity = ("", 0)
        if not self._hardware_pickup:
            box_qos = QoSProfile(
                depth=1, reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(
                String, "/luggage/current_box", self._on_current_box, box_qos,
                callback_group=group)

        state_qos = QoSProfile(
            depth=10, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._state_pub = self.create_publisher(
            VacuumState, "/vacuum/state", state_qos)
        self._diag_pub = self.create_publisher(
            String, "/vacuum/events_json", state_qos)

        if backend_name == "hardware":
            self._transaction = threading.RLock()
            self._pending_mask = None
            self._physical_fault = ""
            io = ExecutorVacuumIo(
                self, group,
                str(self.get_parameter("do0_service").value),
                str(self.get_parameter("do1_service").value),
                self._transaction)
            self._backend = HardwareVacuumBackend(
                io,
                seal_timeout_sec=float(
                    self.get_parameter("seal_timeout_sec").value),
                seal_poll_sec=float(
                    self.get_parameter("seal_poll_sec").value),
                release_timeout_sec=float(
                    self.get_parameter("release_timeout_sec").value),
                blowoff_hold_sec=float(
                    self.get_parameter("blowoff_hold_sec").value))
        else:
            self._backend = StubVacuumBackend()

        self._vacuum_on = False
        self._last_fail_reason = ""

        if self.declare_parameter('enable_legacy_interfaces', False).value and not self._hardware_pickup:
            self.create_service(
                VacuumCommand, "/vacuum/command", self._handle_command,
                callback_group=group)
        self.create_service(
            VacuumCommandV2, "/vacuum/command_v2", self._handle_command_v2,
            callback_group=group)
        self._observer_payload_mask = None
        if self.declare_parameter('observer_payload_mask_barrier', False).value:
            from luggage_planning.attachment.observer_payload_mask import ObserverPayloadMaskBarrier
            self._observer_payload_mask = ObserverPayloadMaskBarrier(self, group, self._panel_frame)
            if backend_name == "hardware":
                # Initialize NONE only after confirming idle outputs and low DI0.
                self._observer_payload_mask.timer.cancel()
        # ST09 F21: identity heartbeat + peer readiness. Attachment effects
        # are admitted per request; refusal preserves backend state (a
        # carried box is never detached by a gate failure). Off = legacy.
        self.declare_parameter("frame_runtime", False)
        self.declare_parameter("frame_identity_json", "")
        self.declare_parameter("frame_peers", "")
        self._frame_runtime = None
        if bool(self.get_parameter("frame_runtime").value):
            import sys as _sys
            from luggage_description.ros_frame_bindings.runtime import (
                node_runtime_from_params)
            self._frame_runtime = node_runtime_from_params(
                self,
                resolved_config={
                    "backend": backend_name,
                    "panel_frame": self._panel_frame,
                },
                modules=[(_sys.modules["__main__"], "module", "application")],
                package_names=["luggage_planning"])

        if self._hardware_pickup:
            from luggage_perception.ros_hardware_pickup import subscribe_epoch
            self._scene_revision = self._bound_scene()
            self._hardware_epoch = subscribe_epoch(self, self._scene_revision)

        state_period = 1.0 / max(1.0, float(
            self.get_parameter("follow_rate_hz").value))
        self.create_timer(state_period, self._state_tick,
                          callback_group=group)

        self.get_logger().info(
            "vacuum_controller ready (backend=%s, panel=%s)"
            % (backend_name, self._panel_frame))

    # ------------------------------------------------------------------

    def _on_current_box(self, msg):
        try:
            self._identity = identity_from_current_box_payload(json.loads(msg.data))
        except ValueError:
            return

    def _panel_transform(self, stamp):
        try:
            return self._tf_buffer.lookup_transform(WORLD, self._panel_frame, stamp)
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException):
            return None

    def _bound_scene(self):
        from luggage_description.runtime_identity import scene_revision_from_path
        runtime = self._frame_runtime
        measured = scene_revision_from_path(self._scene_path) if self._scene_path else ""
        if runtime is not None:
            revision = str(runtime.identity.get("scene_revision") or "").strip()
        elif self._hardware_pickup:
            revision = measured
        else:
            revision = measured or self._scene_revision
            if not revision:
                # Standalone stub without an explicit scene.
                from luggage_description.scene_tf_config_utils import resolve_scene_tf_config_path
                revision = scene_revision_from_path(resolve_scene_tf_config_path(None))
        if not revision or any(value and value != revision for value in (measured, self._scene_revision)):
            raise ValueError("CALIBRATION_REVISION_MISMATCH")
        return revision

    def _handle_command_v2(self, request, response):
        if not isinstance(self._backend, HardwareVacuumBackend):
            return self._command_v2(request, response)
        if not self._transaction.acquire(blocking=False):
            response.success = False
            response.message = "VACUUM_TRANSACTION_BUSY"
            return response
        try:
            return self._command_v2(request, response)
        finally:
            self._transaction.release()

    def _command_v2(self, request, response):
        from luggage_description.frame_contracts import ContractError
        from luggage_planning.attachment.attachment_frame_adapters import handle_vacuum_command_v2
        try:
            revision = self._bound_scene()
            if request.scene_revision != revision:
                raise ValueError("CALIBRATION_REVISION_MISMATCH")
            if self._hardware_pickup:
                epoch = self._hardware_epoch.current
                if epoch is None or epoch.scene_revision != revision:
                    raise ValueError("HARDWARE_PICKUP_IDENTITY_MISSING")
                if not request.box_id.strip():
                    raise ValueError("HARDWARE_PICKUP_IDENTITY_MISSING")
                if request.enable:
                    if request.box_id not in (request.measured_box.id, epoch.identity[0]):
                        raise ValueError("HARDWARE_PICKUP_IDENTITY_MISMATCH")
                    epoch.require_observation(request.measured_box, epoch.identity)
                generation = epoch.arrival_sequence
            else:
                generation = self._identity[1]
            if request.generation != generation:
                raise ValueError("GRASP_BINDING_MISMATCH")
        except (ValueError, OSError) as error:
            response.success = False
            response.message = str(error)
            return response
        if getattr(self, "_frame_runtime", None) is not None:
            try:
                admission = self._frame_runtime.admit_request(
                    str(getattr(request, "request_id", "") or ""),
                    endpoint="/vacuum/command_v2")
                # Attachment is the effect: authorize before the backend call.
                self._frame_runtime.authorize_effect(
                    admission, str(getattr(request, "request_id", "") or ""))
            except ContractError as error:
                response.success = False
                response.message = "%s: %s" % (error.code, error.field)
                return response

        def resolve_tool(stamp_ns):
            # Enable and disable both use the live TCP (stamp_ns is None).
            # Attach must freeze contact, not the detection-stamp observe
            # pose. Neither path reads the physics ground truth.
            stamp = rclpy.time.Time() if stamp_ns is None else rclpy.time.Time(nanoseconds=int(stamp_ns))
            transform = self._panel_transform(stamp)
            if transform is None:
                return None
            translation = transform.transform.translation
            rotation = transform.transform.rotation
            return {
                "contract_version": 2,
                "kind": "pose",
                "frame_id": "world",
                "length_unit": "m",
                "time_basis": "acquisition",
                "scene_revision": revision,
                "request_id": str(request.request_id),
                "stamp_ns": (int(transform.header.stamp.sec) * 10**9
                             + int(transform.header.stamp.nanosec)),
                "reference": "suction_contact_frame",
                "orientation_semantics": "tool_quaternion",
                "position": [translation.x, translation.y, translation.z],
                "quaternion_xyzw": [rotation.x, rotation.y, rotation.z, rotation.w],
            }

        mask = getattr(self, '_observer_payload_mask', None)
        operation_id = '%s:%s:%s:%s' % (request.request_id, request.box_id,
                                       request.generation, 'attach' if request.enable else 'release')
        hardware = isinstance(self._backend, HardwareVacuumBackend)

        def check_binding():
            if self._hardware_pickup:
                if self._hardware_epoch.current != epoch:
                    raise ContractError("GRASP_BINDING_MISMATCH", "generation", generation,
                                        self._hardware_epoch.identity)
                try:
                    bound = self._bound_scene()
                except (ValueError, OSError) as error:
                    raise ContractError("CALIBRATION_REVISION_MISMATCH", "scene_revision",
                                        revision, str(error)) from error
                if bound != revision:
                    raise ContractError("CALIBRATION_REVISION_MISMATCH", "scene_revision", revision, bound)
            elif self._identity[1] != generation:
                raise ContractError("GRASP_BINDING_MISMATCH", "generation", generation, self._identity[1])

        def before_effect():
            # Called only after pose, instance, generation and release admission.
            check_binding()
            if hardware and mask is not None and not mask.initialized:
                ok, reason = self._backend.confirm_empty()
                if not ok:
                    raise ContractError(reason, "physical_state",
                                        "confirmed empty", self._backend.state.value)
            if mask is not None:
                if not mask.transition(1, operation_id):
                    raise ContractError("OBSERVER_PAYLOAD_PENDING_BARRIER_REFUSED",
                                        "observer_payload_mask", "pending", "refused")
                if hardware:
                    self._pending_mask = operation_id
                check_binding()
        response = handle_vacuum_command_v2(
            request, response, scene_revision=revision, generation=generation,
            resolve_tool=resolve_tool, backend=self._backend,
            geometry_policy=self._geometry_policy, before_effect=before_effect)
        physical_effect_succeeded = response.success
        if hardware:
            self._confirm_hardware_effect(request, response)
            if not response.success and response.diagnostic.accepted:
                response.diagnostic.accepted = False
                response.diagnostic.code = response.message
                response.diagnostic.field = "physical_state"
                response.diagnostic.expected = "confirmed IO and observer barrier"
                response.diagnostic.received = self._backend.state.value
        elif mask is not None and response.success:
            state = 2 if request.enable else 0
            if (request.enable and not response.has_measured_attachment) or not mask.transition(
                    state, operation_id, response.conservative_geometry if request.enable else None):
                # The physical effect may already have happened. Leave filtering
                # unresolved and report failure so execution holds; never detach.
                response.success = False
                response.message = 'OBSERVER_PAYLOAD_CONFIRMATION_REFUSED_HOLD_STATE'
        # Publish the latched attach proof before returning to the pick driver.
        if physical_effect_succeeded:
            self._vacuum_on = bool(request.enable)
        qualified = response.success and (not hardware or not request.enable
                                          or response.has_measured_attachment)
        self._last_fail_reason = "" if qualified else str(response.message or "")
        self._publish_state()
        self._publish_event(
            "attach" if request.enable else "detach",
            bool(response.success), str(response.message or ""))
        return response

    def _confirm_hardware_effect(self, request, response):
        # TCP lookup and mask RPC can outlive the evidence used at actuation.
        ok, reason = self._backend.supervise()
        if not ok:
            if response.success:
                response.success = response.has_measured_attachment = False
                response.message = reason
            return
        if self._pending_mask is None:
            return
        if self._backend.state in (VacuumPhase.EMPTY_CONFIRMED, VacuumPhase.RELEASED_CONFIRMED):
            accepted = self._clear_pending_mask()
        elif request.enable and response.success and response.has_measured_attachment:
            accepted = self._observer_payload_mask.transition(
                2, self._pending_mask, response.conservative_geometry)
            if accepted:
                self._pending_mask = None
        else:
            # A sealed but unmeasured load stays PENDING. The wire contract
            # reports physical success with has_measured_attachment=false.
            return
        if not accepted:
            response.success = False
            response.message = "OBSERVER_PAYLOAD_CONFIRMATION_REFUSED_HOLD_STATE"
            return
        ok, reason = self._backend.supervise()
        if not ok:
            # An observer RPC can block well beyond the IO freshness window.
            self._supervise_hardware()
            response.success = response.has_measured_attachment = False
            response.message = reason

    def _clear_pending_mask(self):
        if not self._observer_payload_mask.transition(0, self._pending_mask):
            return False
        self._pending_mask = None
        return True

    def _handle_command(self, request, response):
        if self._hardware_pickup:
            response.success = False
            response.message = "VACUUM_MEASURED_COMMAND_REQUIRED"
            return response
        if self._frame_runtime is not None:
            from luggage_description.frame_contracts import ContractError
            try:
                self._frame_runtime.authorize_legacy_effect()
            except ContractError as error:
                response.success = False
                response.message = "%s: %s" % (error.code, error.field)
                return response
        if request.enable:
            response.success = False
            response.message = "VACUUM_MEASURED_COMMAND_REQUIRED"
        else:
            response.success, response.message = self._backend.detach({})
            self._vacuum_on = False
        self._last_fail_reason = "" if response.success else response.message
        self._publish_state()
        self._publish_event("attach" if request.enable else "detach", response.success, response.message)
        return response

    def _state_tick(self):
        if not isinstance(self._backend, HardwareVacuumBackend):
            if self._backend.is_attached() and self._panel_transform(rclpy.time.Time()) is None:
                return
            self._publish_state()
            return
        if not self._transaction.acquire(blocking=False):
            return
        try:
            self._supervise_hardware()
        finally:
            self._transaction.release()

    def _supervise_hardware(self):
        backend = self._backend
        was_attached = backend.is_attached()
        ok, message = backend.supervise()
        if ok and was_attached and not backend.is_attached():
            self._last_fail_reason = ""
            self._publish_event("release_reconciled", True, message)
        fault = "" if ok else message
        mask = self._observer_payload_mask
        if fault != self._physical_fault:
            self._publish_event("physical", ok, message)
            if self._last_fail_reason == self._physical_fault:
                self._last_fail_reason = ""
            self._physical_fault = fault
        if not ok:
            self._last_fail_reason = message
            if mask and mask.initialized and self._pending_mask is None:
                if mask.transition(1, "vacuum-supervision"):
                    self._pending_mask = "vacuum-supervision"
        elif backend.state in (VacuumPhase.EMPTY_CONFIRMED, VacuumPhase.RELEASED_CONFIRMED):
            self._vacuum_on = False
            if mask and not mask.initialized:
                mask._initialize()
            if self._pending_mask is not None and not self._clear_pending_mask():
                self._last_fail_reason = "OBSERVER_PAYLOAD_CONFIRMATION_REFUSED_HOLD_STATE"
        self._publish_state()

    def _publish_state(self):
        state = VacuumState()
        state.attached = bool(self._backend.is_attached())
        state.vacuum_on = bool(self._vacuum_on)
        state.fail_reason = self._last_fail_reason or ""
        if isinstance(self._backend, HardwareVacuumBackend):
            reading = self._backend.samples.read()
            # Legacy empty-view admission understands only the two booleans.
            # Never renew an off/unattached heartbeat on missing evidence.
            if not state.attached and self._backend.state not in (
                    VacuumPhase.EMPTY_CONFIRMED, VacuumPhase.RELEASED_CONFIRMED):
                return
            if not state.attached and reading.bits != EMPTY:
                return
            if reading.bits is not None:
                state.vacuum_on = bool(reading.bits[1])
        self._state_pub.publish(state)

    def _publish_event(self, event, ok, message):
        record = {
            "event": event,
            "ok": bool(ok),
            "message": message,
            "follow_skipped": 0,
        }
        if isinstance(self._backend, HardwareVacuumBackend):
            reading = self._backend.samples.read()
            record.update(phase=self._backend.state.value, physical=reading.physical,
                          reason=reading.reason, stamp_ns=reading.stamp_ns,
                          source_instance=reading.source_instance, sequence=reading.sequence,
                          attached=self._backend.is_attached())
        self._diag_pub.publish(String(data=json.dumps(
            record, sort_keys=True)))


def main(argv=None):
    # On Ctrl+C, join the dedicated TF listener before invalidating its ROS context.
    rclpy.init(args=argv, signal_handler_options=SignalHandlerOptions.SIGTERM)
    node = VacuumControllerNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.remove_node(node)
        executor.shutdown()
        listener = getattr(node, "_tf_listener", None)
        tf_exec = getattr(listener, "executor", None) if listener else None
        if tf_exec is not None:
            tf_exec.shutdown()
            thread = getattr(listener, "dedicated_listener_thread", None)
            if thread is not None:
                thread.join(timeout=2.0)
        tf_node = getattr(node, "_tf_node", None)
        node.destroy_node()
        if tf_node is not None:
            tf_node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
