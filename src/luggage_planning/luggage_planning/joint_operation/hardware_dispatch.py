"""One-use hardware grants on the planning host's monotonic clock."""

from dataclasses import dataclass
import math
import threading
import time
import uuid

from .certification import execution_limits
from .stop_confirmation import verified_executor_stop


class GrantRefused(ValueError):
    """Definitive refusal or a request that was never sent."""


@dataclass
class HardwareTicket:
    request: object
    stop: object = None
    status: object = None
    verified: bool = False
    authorized_ns: int = 0


class HardwareDispatch:
    def __init__(self, node, record):
        from luggage_msgs.msg import ExecutorStopStateV1
        from luggage_msgs.srv import AuthorizeHardwareLegV1
        from rclpy.qos import DurabilityPolicy, QoSProfile
        self.request = AuthorizeHardwareLegV1.Request
        self.client = node.create_client(AuthorizeHardwareLegV1, '/trajectory_executor/authorize_hardware_leg_v1')
        self.record = record
        self.profile = None
        self.last_grant = None
        self._lock = threading.Lock()
        self._receipt = None
        self._subscription = node.create_subscription(
            ExecutorStopStateV1, '/trajectory_executor/stop_state_v1', self._receive,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def _receive(self, receipt):
        with self._lock:
            old = self._receipt
            if (old is None or receipt.source_instance != old.source_instance
                    or receipt.request_sequence > old.request_sequence):
                self._receipt = receipt

    def _call(self, request, deadline):
        from rclpy.serialization import serialize_message
        if not self.client.service_is_ready() or time.monotonic() >= deadline:
            raise GrantRefused('HARDWARE_AUTHORIZATION_UNAVAILABLE')
        self.record('hardware_request', serialize_message(request))
        future = self.client.call_async(request)
        ready = threading.Event()
        future.add_done_callback(lambda _: ready.set())
        if not ready.wait(max(0., min(2., deadline-time.monotonic()))):
            raise TimeoutError('HARDWARE_AUTHORIZATION_TIMEOUT')
        response = future.result()
        self.record('hardware_response', serialize_message(response))
        if response.authorization_id != request.authorization_id:
            raise RuntimeError('HARDWARE_AUTHORIZATION_ID_MISMATCH')
        if not response.accepted:
            raise GrantRefused('HARDWARE_AUTHORIZATION_REFUSED:' + response.reason)
        return response

    def freeze(self, deadline):
        if self.profile is None:
            profile = self._call(self.request(command=self.request.PROFILE), deadline)
            if (profile.backend != 'waypoint' or not profile.controller_session
                    or len(profile.profile_digest) != 64
                    or not (1. <= profile.velocity_deg_s <= 18.
                            and profile.velocity_deg_s + 1. <= profile.acceleration_deg_s2 <= 20.)):
                raise ValueError('INVALID_WAYPOINT_PROFILE')
            self.profile = profile
        return self.profile.controller_session

    def prepare(self, trajectory, request_id, digest, index, name, limits, deadline):
        from elfin_trajectory_executor.hardware_authorization import trajectory_digest
        velocity, acceleration = execution_limits(*limits, hardware=True)
        profile = self.profile
        if (max(velocity) > math.radians(profile.velocity_deg_s)
                or max(acceleration) > math.radians(profile.acceleration_deg_s2)):
            raise ValueError('CERTIFIED_LIMITS_EXCEED_CONTROLLER')
        return HardwareTicket(self.request(command=self.request.AUTHORIZE,
            authorization_id=uuid.uuid4().hex, request_id=request_id, plan_digest=digest,
            leg_index=index, leg_name=name, trajectory_digest=trajectory_digest(trajectory),
            profile_digest=profile.profile_digest, expected_backend='waypoint',
            controller_session=profile.controller_session,
            expires_monotonic_ns=min(int(deadline*1e9), time.monotonic_ns()+2_000_000_000)))

    def authorize(self, ticket, deadline):
        req = ticket.request
        ticket.authorized_ns = time.time_ns()
        response = self._call(req, deadline)
        if (not self._matches(req, response) or time.monotonic_ns() >= req.expires_monotonic_ns):
            raise ValueError('HARDWARE_PROFILE_CHANGED_OR_EXPIRED')
        self.last_grant = ticket

    @staticmethod
    def _matches(req, response):
        return (response.accepted and response.authorization_id == req.authorization_id
                and response.controller_session == req.controller_session
                and response.profile_digest == req.profile_digest
                and response.backend == req.expected_backend)

    def _query(self, ticket, command):
        return self.client.call_async(self.request(command=command,
            authorization_id=ticket.request.authorization_id,
            controller_session=ticket.request.controller_session))

    def stop(self, ticket):
        if ticket.stop is None:
            ticket.stop = self._query(ticket, self.request.STOP)

    def succeeded(self, ticket):
        if ticket.status is None:
            ticket.status = self._query(ticket, self.request.STATUS)
        if not ticket.status.done():
            return None
        reply = ticket.status.result()
        return (self._matches(ticket.request, reply) and bool(reply.goal_id) and reply.succeeded)

    def stopped(self, ticket, dispatch_stamp_ns, now_ns):
        if ticket.verified:
            return True
        if ticket.stop is None or not ticket.stop.done():
            return False
        reply = ticket.stop.result()
        if not self._matches(ticket.request, reply):
            return False
        if not reply.goal_id:
            # STOP can precede binding the reserved FJT to its ROS goal ID.
            if ticket.status is not None:
                if not ticket.status.done():
                    return False
                reply = ticket.status.result()
                if not self._matches(ticket.request, reply):
                    return False
            if not reply.goal_id:
                ticket.status = self._query(ticket, self.request.STATUS)
                return False
        with self._lock:
            receipt = self._receipt
        if not verified_executor_stop(receipt, ticket.request.controller_session, reply.goal_id,
                                      dispatch_stamp_ns, now_ns):
            return False
        from rclpy.serialization import serialize_message
        self.record('executor_stop_confirmed', serialize_message(receipt))
        ticket.verified = True
        return True

    def recovery_stop(self, plan, controller_session, deadline, cancelled):
        """Fence the last grant even for a timeout between successful legs.

        A stopped leg already has a verified receipt. STOP is idempotent for
        the same grant. Recheck the executor's current binding and receipt
        before permitting the owner to continue.
        """
        ticket = self.last_grant
        if (ticket is None or ticket.request.controller_session != controller_session
                or ticket.request.request_id != plan.identity.request_id
                or ticket.request.plan_digest != plan.plan_digest):
            raise ValueError('RECOVERY_STOP_GRANT_MISMATCH')
        self.stop(ticket)
        while time.monotonic() < deadline and not cancelled():
            if self.stopped(ticket, ticket.authorized_ns, time.time_ns()):
                status = self._call(self.request(command=self.request.STATUS,
                    authorization_id=ticket.request.authorization_id,
                    controller_session=controller_session), deadline)
                with self._lock:
                    receipt = self._receipt
                if (not self._matches(ticket.request, status)
                        or not verified_executor_stop(receipt, controller_session,
                            status.goal_id, ticket.authorized_ns, time.time_ns())):
                    break
                return receipt
            time.sleep(.01)
        raise ValueError('RECOVERY_CONTROLLER_STOP_UNCONFIRMED')
