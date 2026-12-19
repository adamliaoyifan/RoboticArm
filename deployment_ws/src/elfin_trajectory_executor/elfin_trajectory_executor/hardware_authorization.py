"""Local, one-use S20 authorization. No ROS or CPS imports."""

from copy import deepcopy
import hashlib
import json
import threading
import time

from .waypoint_profile import validate_trajectory


def trajectory_digest(trajectory):
    """Hash exact binary64 round trips, field lengths, order and integer ROS durations."""
    error = validate_trajectory(trajectory)
    if error:
        raise ValueError(error)
    rows = [(p.time_from_start.sec, p.time_from_start.nanosec,
             list(p.positions), list(p.velocities), list(p.accelerations),
             list(getattr(p, 'effort', ()))) for p in trajectory.points]
    wire = json.dumps(['S20/FJT/v1', list(trajectory.joint_names), rows],
                      allow_nan=False, separators=(',', ':'))
    return hashlib.sha256(wire.encode()).hexdigest()


def _digest(value):
    return len(value) == 64 and all(c in '0123456789abcdef' for c in value)


class LegAuthorization:
    """Serializes the service, FJT reservation, execution and stop races.

    MoveIt generates its own FJT UUID. Retain its association with the last
    grant through terminal delivery so a STOP can still win against success.
    """
    def __init__(self, iface):
        self._iface = iface
        self._lock = threading.Lock()
        self._seen = set()
        self._grant = None
        self._state = 'idle'
        self._goal = ''
        self._cancel = None
        self._stopped = False

    def handle(self, request, response):
        with self._lock:
            iface = self._iface
            response.authorization_id = request.authorization_id
            response.controller_session = iface.vacuum_sample.source_instance
            response.profile_digest = iface.profile_digest
            response.backend = iface._execution_backend
            try:
                if request.command in (request.PROFILE, request.AUTHORIZE):
                    if (not iface.is_ready or response.backend != 'waypoint'
                            or not response.profile_digest):
                        raise ValueError('STRICT_WAYPOINT_NOT_READY')
                    response.velocity_deg_s, response.acceleration_deg_s2 = iface._command_limits()
                    if request.command == request.AUTHORIZE:
                        self._register(request)
                elif request.command in (request.STOP, request.STATUS):
                    # STOP and AUTHORIZE are independent DDS requests. Fence a
                    # late registration even if its revocation arrived first.
                    if (request.command == request.STOP and request.authorization_id
                            and request.controller_session == response.controller_session):
                        self._seen.add(request.authorization_id)
                    if (self._grant is None or request.authorization_id != self._grant.authorization_id
                            or request.controller_session != response.controller_session):
                        raise ValueError('UNKNOWN_HARDWARE_LEG')
                    if request.command == request.STOP and not self._stopped:
                        self._stopped = True
                        if self._state in ('pending', 'succeeded'):
                            # Before FJT binding, use the grant ID for this stop only.
                            self._goal = self._goal or request.authorization_id
                            self._state = 'finished'
                            iface._cancel_motion(self._goal)
                        elif self._cancel is not None:
                            self._cancel.set()
                    response.goal_id = self._goal
                    response.succeeded = self._state == 'succeeded' and not self._stopped
                else:
                    raise ValueError('UNKNOWN_HARDWARE_COMMAND')
                response.accepted = True
            except ValueError as error:
                response.reason = str(error)
            return response

    def _register(self, request):
        now = time.monotonic_ns()
        if (self._state in ('reserved', 'executing')
                or (self._state == 'pending' and self._grant.expires_monotonic_ns > now)):
            raise ValueError('HARDWARE_GRANT_BUSY')
        if (not request.authorization_id.strip() or request.authorization_id in self._seen
                or not request.request_id.strip() or not request.leg_name.strip()
                or not _digest(request.plan_digest) or not _digest(request.trajectory_digest)
                or not self._current(request)):
            raise ValueError('INVALID_OR_REPLAYED_HARDWARE_GRANT')
        self._seen.add(request.authorization_id)
        self._grant = deepcopy(request)
        self._goal, self._cancel, self._stopped = '', None, False
        self._state = 'pending'

    def _current(self, grant):
        return (grant.expires_monotonic_ns > time.monotonic_ns()
                and grant.controller_session == self._iface.vacuum_sample.source_instance
                and grant.expected_backend == self._iface._execution_backend == 'waypoint'
                and grant.profile_digest == self._iface.profile_digest)

    def reserve(self, trajectory):
        with self._lock:
            if self._state != 'pending':
                return False
            # Even a mismatched attempt burns the grant.
            self._state = 'finished'
            if (not self._current(self._grant)
                    or trajectory_digest(trajectory) != self._grant.trajectory_digest):
                return False
            self._state = 'reserved'
            return True

    def begin(self, trajectory, goal_id, cancel):
        with self._lock:
            if self._state != 'reserved' or not goal_id:
                raise ValueError('HARDWARE_GRANT_REQUIRED')
            self._state = 'executing'
            self._goal, self._cancel = goal_id, cancel
            if self._stopped:
                cancel.set()
            if (not self._current(self._grant)
                    or trajectory_digest(trajectory) != self._grant.trajectory_digest):
                raise ValueError('HARDWARE_GRANT_CHANGED')
            return self._grant

    def finish(self, success):
        with self._lock:
            success = success and not self._stopped and self._state == 'executing'
            self._state = 'succeeded' if success else 'finished'
            self._cancel = None
            return success
