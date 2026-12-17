"""ROS observation requests. The estimate worker completes the selected acquisition."""
import json
import threading
import time
from pathlib import Path
from uuid import uuid4

from rclpy.action import ActionServer, CancelResponse
from rclpy.clock import Clock, ClockType
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.task import Future
from std_msgs.msg import String

from luggage_msgs.action import ObservePickup
from luggage_perception.pickup_window import PickupWindows, Request

WINDOW_TOPIC = '/luggage/pickup_window'


def window_qos():
    return QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class PickupObservationServer:
    def __init__(self, node, group, identity, *, event_driven):
        self.node = node
        self.identity = identity
        self.event_driven = event_driven
        self.evidence = None
        root = node.declare_parameter('pickup_evidence_dir', '').value
        if root == 'auto':
            run = time.strftime('%Y%m%d_%H%M%S') + '_' + uuid4().hex[:8]
            root = Path.home() / 'robotarm_bags' / 'picks' / run
        if root and root != 'disabled':
            from luggage_perception.pickup_evidence import PickupEvidence
            path = Path(root).expanduser()
            self.evidence = PickupEvidence(path)
            node.get_logger().info(f'Local pickup records: {path}')
        self.windows = PickupWindows()
        self.lock = threading.RLock()
        self.future = None
        self.owner = None
        self.signal = node.create_publisher(String, WINDOW_TOPIC, window_qos())
        self.server = ActionServer(
            node, ObservePickup, '/luggage_detector/observe_pickup', self.execute,
            cancel_callback=lambda goal: CancelResponse.ACCEPT, callback_group=group)
        node.create_timer(.02, self.expire, callback_group=group,
                          clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _signal(self, window):
        data = {} if window is None else dict(
            request_id=window.request.request_id, after_ns=window.lower_ns,
            deadline_ns=window.deadline_ns, instance_id=window.identity[0],
            generation=window.identity[1])
        self.signal.publish(String(data=json.dumps(data)))

    def _begin(self, request, goal):
        with self.lock:
            status, value = self.windows.begin(
                request, self.identity(), self.node.get_clock().now().nanoseconds)
            if status == 'START':
                self.owner = goal
                self.future = Future()
                if self.evidence and not self.evidence.begin(request.request_id):
                    self.node.get_logger().error('Evidence admission failed for ' + request.request_id)
                self._signal(value)
            elif status != 'JOIN':
                ready = Future()
                ready.set_result(value if status == 'COMPLETED' else ObservePickup.Result(
                    request_id=request.request_id, reason=status))
                return ready
            return self.future

    async def execute(self, goal):
        args = goal.request
        request = Request(args.request_id, args.instance_id, args.generation,
                          args.after_stamp_ns, args.timeout_sec)
        result = await self._begin(request, goal)
        if goal.is_cancel_requested:
            goal.canceled()
            return ObservePickup.Result(request_id=request.request_id, reason='CANCELED')
        if result.success:
            goal.succeed()
        else:
            goal.abort()
        return result

    async def detect(self, request, response):
        result = await self._begin(Request(uuid4().hex, '', 0, 0, 20.), None)
        response.success = result.success
        response.message = result.reason
        response.luggage = result.luggage
        return response

    def invalidate(self, reason):
        """A revoked camera or floor reference cannot finish an admitted request."""
        with self.lock:
            if self.windows.active:
                self._finish(ObservePickup.Result(reason=reason))

    def expire(self):
        with self.lock:
            if self.windows.active is None:
                return
            reason = self.windows.invalid_reason(self.identity())
            if self.owner and self.owner.is_cancel_requested:
                reason = 'CANCELED'
            if reason:
                self._finish(ObservePickup.Result(reason=reason))

    def accepts(self, yolo, stamp_ns):
        with self.lock:
            self.expire()
            window = self.windows.active
            if window is None:
                return not self.event_driven
            # The detector accepts only a co-stamped YoloDetections/depth join.
            return window.accepts(yolo.instance_id, yolo.generation, stamp_ns, stamp_ns)

    def observe(self, frame, evaluate, *, domain=None):
        with self.lock:
            self.expire()
            window = self.windows.active
            stamp = frame.header.stamp
            stamp_ns = stamp.sec * 10**9 + stamp.nanosec
            if window is None or not window.accepts(
                    frame.instance_id, frame.generation, stamp_ns, stamp_ns):
                return
            window.frames += 1
            if self.owner:
                self.owner.publish_feedback(ObservePickup.Feedback(frames_seen=window.frames))
            reason = evaluate(frame)
            if reason:
                window.reason = reason
                return
            self._finish(ObservePickup.Result(
                success=True, reason='ok', observation_id=uuid4().hex,
                rgb_stamp_ns=stamp_ns, depth_stamp_ns=stamp_ns, luggage=[frame.box]),
                domain=domain)

    def _finish(self, result, *, domain=None):
        window = self.windows.active
        result.request_id = window.request.request_id
        result.camera_epoch = window.identity[2]
        self.windows.finish(result)
        self._signal(None)
        record = dict(request_id=result.request_id, observation_id=result.observation_id,
                      started_ns=window.started_ns, finished_ns=time.monotonic_ns(),
                      instance_id=window.identity[0], generation=window.identity[1],
                      camera_epoch=result.camera_epoch, source_lower_bound_ns=window.lower_ns,
                      rgb_stamp_ns=result.rgb_stamp_ns, depth_stamp_ns=result.depth_stamp_ns,
                      success=result.success, reason=result.reason, frames_seen=window.frames)
        if self.evidence:
            selected = {}
            if result.success:
                selected['pick'] = result.luggage[0]
                if domain is not None and domain.valid:
                    selected['top_domain'] = domain
            self.evidence.end(**record, selected=selected,
                              suction_capture=getattr(self.node, '_suction_input_capture', None))
        self.node.get_logger().info('pickup_observation ' + json.dumps(record))
        self.future.set_result(result)
        self.owner = self.future = None

    def destroy(self):
        with self.lock:
            if self.windows.active:
                self._finish(ObservePickup.Result(reason='SHUTDOWN'))
        self.server.destroy()
        if self.evidence:
            self.evidence.close()
            if not self.evidence.flush(timeout=5.) or self.evidence.errors:
                self.node.get_logger().error('Incomplete pickup evidence: ' + str(self.evidence.errors))
