"""
实机代码 (site / real-cell). Not part of the Gazebo simulation stack.

huayan_interface.py
~~~~~~~~~~~~~~~~~~~
Real-hardware backend for the Elfin S20 trajectory executor.

Wraps the HuayanRobot CPSClient Python SDK (CPS.so / CPS.pyd, V1.0.11.0).
Handles the full connection lifecycle, trajectory execution, and error
recovery so the action server can treat hardware interaction as a simple
blocking call.

Connection lifecycle
--------------------
connect()
    TCP + FSM-aware enable. StandBy (FSM 33) treats Connect2Box /
    Electrify / Connect2Controller 20018 as already-done. Does not
    GrpReset a standing arm.

connect(monitor_only=True)
    HRIF_Connect → HRIF_Connect2Box only. Used by cps_telemetry for bags.
    Does not electrify or enable the servo.

execute(trajectory, feedback_fn, cancel_flag)
    For each waypoint:
        HRIF_WayPoint (joint move, blending on intermediates)
        poll HRIF_IsBlendingDone / HRIF_IsMotionDone
        call feedback_fn with live joint positions

disconnect()
    HRIF_GrpDisable → HRIF_DisConnect. BlackOut only if
    power_off_on_disconnect=True (Ctrl+C must not cut 48 V).

Error / reconnect strategy
--------------------------
* HRIF_ calls that return nRet > 0 are treated as hard errors: execution
  stops, HRIF_GrpStop is called, and RESULT_ERROR is returned.
* Reconnect is permitted only between goals. A fault or unverified stop
  blocks reconnection and new commands for the lifetime of this interface.
* A verified cancellation leaves the interface STOPPED until a new goal
  explicitly goes through the full readiness check.
"""

from __future__ import annotations

import math
import threading
import time
import uuid
from dataclasses import dataclass, replace
from enum import Enum, auto
from typing import Callable, List, Optional, Tuple

from . import waypoint_profile as profile
from .vacuum_io import VacuumAcquisition
from .waypoint_profile import (
    MAX_CONTROLLER_LIMIT_FRACTION, PREFLIGHT_FAILED_LOG,
    max_joint_delta_deg, safe_waypoint_profile,
)
from .record_profiles import fault_dict_from_reads, joint_motion_sample, next_acc_and_jerk
from .cps_parse import (
    RobotState,
    parse_robot_state,
    acs_from_read_act_pos,
    as_bit,
    as_float_list,
    choose_joint_vel_deg,
    finite_diff_deg_s,
    joints_moved_deg,
    tcp_from_read_act_pos,
)
from .servo_j import (
    densify_servo_j_path,
    limit_servo_braking,
    servo_j_hold_count,
)

# ---------------------------------------------------------------------------
# Result codes (mirrors control_msgs/action/FollowJointTrajectory constants)
# ---------------------------------------------------------------------------
RESULT_SUCCESSFUL = 0
RESULT_PREEMPTED = -5
RESULT_INVALID_GOAL = -2
RESULT_ERROR = -6

# ---------------------------------------------------------------------------
# Constants
# ---------------------------------------------------------------------------
BOX_ID = 0
RBT_ID = 0
TCP_NAME = 'TCP'
UCS_NAME = 'Base'

MAX_RECONNECT_RETRIES = 3
CONTROLLER_START_TIMEOUT_S = 30.0
POLL_INTERVAL_S = 0.05          # 20 Hz feedback polling
DEFAULT_VELOCITY_DEG = MAX_VELOCITY_DEG = profile.S20_MAX_VELOCITY_DEG
DEFAULT_ACCEL_DEG = profile.DEFAULT_COMMAND_ACCEL_DEG
DEFAULT_CONTROLLER_LIMIT_FRACTION = MAX_CONTROLLER_LIMIT_FRACTION
STOP_TIMEOUT_S = 2.0
STOP_POLL_S = 0.020
STOP_HOLD_NS = 100_000_000
MAX_SAMPLE_GAP_NS = 50_000_000
STILL_RAD_S = 0.01
BACKEND_WAYPOINT = "waypoint"
BACKEND_SERVO_J = "servo_j"
BACKEND_SERVO_ESJ = "servo_esj"  # rejected on this S20 (Push 20006/20007)
# MoveIt TOTG densifies OMPL paths to sub-degree samples. Each sample is a
# full HRIF_WayPoint MoveJ; blasting those at default_vel looks like the
# arm is jumping back and forth. Keep only real via points.
WAYPOINT_MIN_DELTA_DEG = 2.0
BLEND_START_TIMEOUT_S = 0.4     # IsBlendingDone is true while idle
STATE_REFUSE = 20018  # command prohibited in current FSM
FSM_BOX_DISCONNECT = 2
FSM_BOX_CONNECTING = 3
FSM_ESTOP = 5
FSM_BLACKOUTING = 6
FSM_BLACKOUT = 7
FSM_ELECTRIFYING = 8
FSM_COLLISION_STOP = 21
FSM_ERROR = 22
FSM_ENABLING = 23
FSM_DISABLE = 24
FSM_STANDBY = 33


def cps_step_ok(n_ret: int, allow_refuse: bool) -> bool:
    if int(n_ret) == 0:
        return True
    return bool(allow_refuse) and int(n_ret) == STATE_REFUSE


def connect2box_allow_refuse(fsm_id: Optional[int]) -> bool:
    return fsm_id is None or int(fsm_id) not in (
        FSM_BOX_DISCONNECT, FSM_BOX_CONNECTING)


def electrify_allow_refuse(fsm_id: Optional[int]) -> bool:
    return fsm_id is not None and int(fsm_id) >= FSM_ENABLING


def already_motion_ready(fsm_id: Optional[int]) -> bool:
    """StandBy (33) or later: servos enabled. Skip GrpReset / GrpEnable."""
    return fsm_id is not None and int(fsm_id) >= FSM_STANDBY


def hrif_waypoint_joint(
    cps,
    joints_deg: List[float],
    vel_deg: float,
    accel_deg: float,
    radius: float,
    cmd_id: str,
    box_id: int = BOX_ID,
    rbt_id: int = RBT_ID,
    tcp: str = TCP_NAME,
    ucs: str = UCS_NAME,
):
    """Call Python ``CPSClient.HRIF_WayPoint`` for a joint-space MoveJ.

    The C API takes 12 separate doubles. The Python SDK takes two length-6
    lists: unused PCS, then ACS. Passing the C layout raises
    ``TypeError: takes 16 positional arguments but 26 were given``.
    """
    joints = [float(v) for v in joints_deg]
    if len(joints) != 6:
        raise ValueError("HRIF_WayPoint ACS needs 6 joints, got %s" % len(joints))
    return cps.HRIF_WayPoint(
        box_id,
        rbt_id,
        0,
        [0.0] * 6,
        joints,
        tcp,
        ucs,
        float(vel_deg),
        float(accel_deg),
        float(radius),
        1,
        0,
        0,
        0,
        str(cmd_id),
    )


def hrif_init_servo_esj(
    cps,
    box_id: int = BOX_ID,
    rbt_id: int = RBT_ID,
):
    """Clear the servo point buffer. This CPS rejects PushServoJ with 40071
    until InitServoEsJ has run. PushServoEsJ itself stays unused."""
    return cps.HRIF_InitServoEsJ(box_id, rbt_id)


def hrif_start_servo(
    cps,
    servo_time: float,
    lookahead_time: float,
    box_id: int = BOX_ID,
    rbt_id: int = RBT_ID,
):
    return cps.HRIF_StartServo(
        box_id, rbt_id, float(servo_time), float(lookahead_time))


def hrif_push_servo_j(
    cps,
    joints_deg: List[float],
    box_id: int = BOX_ID,
    rbt_id: int = RBT_ID,
):
    joints = [float(v) for v in joints_deg]
    if len(joints) != 6:
        raise ValueError("HRIF_PushServoJ ACS needs 6 joints, got %s" % len(joints))
    return cps.HRIF_PushServoJ(box_id, rbt_id, joints)


def read_positive_joint_limits(cps, method_name: str) -> Optional[List[float]]:
    """Read one six-axis CPS limit vector, returning ``None`` if unavailable."""
    method = getattr(cps, method_name, None)
    if not callable(method):
        return None
    result = []
    try:
        n_ret = method(BOX_ID, RBT_ID, result)
    except Exception:
        return None
    return profile.parse_joint_limit_row(result) if n_ret == 0 else None


def decimate_joint_waypoints(
    joints_deg: List[List[float]],
    *,
    min_delta_deg: float = WAYPOINT_MIN_DELTA_DEG,
    start_deg: Optional[List[float]] = None,
) -> List[int]:
    """Keep last pose plus via points that actually move the arm.

    TOTG samples closer than ``min_delta_deg`` to the last kept pose (or to
    ``start_deg``) are dropped so Huayan does not MoveJ-chatter.
    """
    n = len(joints_deg)
    if n == 0:
        return []
    kept: List[int] = []
    ref = list(start_deg) if start_deg is not None and len(start_deg) >= 6 else None
    for i in range(n - 1):
        q = joints_deg[i]
        if ref is None:
            kept.append(i)
            ref = list(q)
            continue
        if max_joint_delta_deg(q, ref) >= min_delta_deg:
            kept.append(i)
            ref = list(q)
    last_q = joints_deg[-1]
    if not kept:
        kept.append(n - 1)
    elif max_joint_delta_deg(last_q, joints_deg[kept[-1]]) > 1e-6:
        kept.append(n - 1)
    else:
        kept[-1] = n - 1
    return kept


class ConnectionState(Enum):
    DISCONNECTED = auto()
    CONNECTING = auto()
    READY = auto()
    EXECUTING = auto()
    STOPPING = auto()
    STOPPED = auto()
    ERROR = auto()


@dataclass(frozen=True)
class StopReceipt:
    goal_id: str
    request_sequence: int
    stamp_ns: int
    stop_return_code: int
    robot_state: Optional[RobotState]
    standstill_confirmed: bool
    stop_confirmed: bool
    fault_latched: bool
    reason: str


@dataclass
class _StandstillWindow:
    previous_ns: Optional[int] = None
    previous_deg: Optional[List[float]] = None
    since_ns: Optional[int] = None

    def observe(self, stamp_ns, joints_deg):
        if len(joints_deg) != 6 or not all(map(math.isfinite, joints_deg)):
            raise ValueError("invalid joint sample")
        if self.previous_ns is not None:
            gap = stamp_ns - self.previous_ns
            if gap <= 0:
                raise ValueError("non-increasing joint timestamp")
            delta = math.radians(max_joint_delta_deg(joints_deg, self.previous_deg))
            if gap > MAX_SAMPLE_GAP_NS or delta > STILL_RAD_S * gap / 1e9:
                self.since_ns = None
            elif self.since_ns is None:
                self.since_ns = self.previous_ns
        self.previous_ns = stamp_ns
        self.previous_deg = list(joints_deg)
        return self.since_ns is not None and stamp_ns - self.since_ns >= STOP_HOLD_NS


@dataclass
class _StopProbe:
    code: int = -1
    acquired_ns: Optional[int] = None
    state: Optional[RobotState] = None
    still: bool = False
    detail: str = "stop verification timed out"


def goal_tolerances_deg():
    """Use the installed trajectory controller's joint order and radian limits."""
    from pathlib import Path
    from ament_index_python.packages import get_package_share_directory
    import yaml

    path = Path(get_package_share_directory("elfin_control")) / "config/elfin_controllers.yaml"
    params = yaml.safe_load(path.read_bytes())["elfin_arm_controller"]["ros__parameters"]
    if tuple(params["joints"]) != profile.JOINT_NAMES:
        raise ValueError("Controller joint order does not match S20")
    goals = [params["constraints"][joint]["goal"] for joint in profile.JOINT_NAMES]
    if not all(type(goal) is float and math.isfinite(goal) and goal > 0 for goal in goals):
        raise ValueError("Positive finite controller goal tolerances required")
    return tuple(map(math.degrees, goals))


class HuayanInterface:
    """
    Real-hardware backend for the Elfin S20 via HuayanRobot CPSClient SDK.

    Parameters
    ----------
    node : rclpy.node.Node
        Parent node for logging.
    robot_ip : str
        Controller IP address (default '192.168.0.10').
    robot_port : int
        Controller port (default 10003).
    default_velocity_deg : float
        Fallback joint velocity in °/s when trajectory time hints are absent.
    max_velocity_deg : float
        Upper clamp on computed velocity.
    command_acceleration_deg : float
        Scalar MoveJ acceleration capped at 20 deg/s^2. Reported controller
        limits may reduce it further.
    controller_limit_fraction : float
        Fraction of reported controller velocity/acceleration limits available
        to generated commands. Values above 0.8 are rejected.
    power_off_on_disconnect : bool
        If True, HRIF_BlackOut on teardown (cuts 48 V). Default False.
    """

    JOINT_NAMES = profile.JOINT_NAMES
    JOINT_LIMITS_DEG = profile.JOINT_LIMITS_DEG

    def __init__(
        self,
        node,
        robot_ip: str = '192.168.0.10',
        robot_port: int = 10003,
        default_velocity_deg: float = DEFAULT_VELOCITY_DEG,
        max_velocity_deg: float = MAX_VELOCITY_DEG,
        command_acceleration_deg: float = DEFAULT_ACCEL_DEG,
        controller_limit_fraction: float = DEFAULT_CONTROLLER_LIMIT_FRACTION,
        power_off_on_disconnect: bool = False,
        execution_backend: str = BACKEND_WAYPOINT,
        poll_interval_s: float = POLL_INTERVAL_S,
        blend_start_timeout_s: float = BLEND_START_TIMEOUT_S,
        stop_callback: Optional[Callable[[StopReceipt], None]] = None,
        strict_hardware: bool = True,
    ) -> None:
        self._node = node
        self._ip = robot_ip
        self._port = robot_port
        self._default_vel = default_velocity_deg
        self._max_vel = max_velocity_deg
        self._command_accel = command_acceleration_deg
        self._controller_limit_fraction = float(controller_limit_fraction)
        if (
            not math.isfinite(self._controller_limit_fraction)
            or self._controller_limit_fraction <= 0.0
            or self._controller_limit_fraction > MAX_CONTROLLER_LIMIT_FRACTION
        ):
            raise ValueError(
                "controller_limit_fraction must be in (0, %.3f]"
                % MAX_CONTROLLER_LIMIT_FRACTION
            )
        self._power_off_on_disconnect = bool(power_off_on_disconnect)
        backend = str(execution_backend).strip().lower()
        from .hardware_authorization import LegAuthorization
        if type(strict_hardware) is not bool:
            raise ValueError("strict_hardware must be an explicit boolean")
        self.authorization = LegAuthorization(self) if strict_hardware else None
        self._goal_tolerances_deg = goal_tolerances_deg() if strict_hardware else None
        if strict_hardware and backend != BACKEND_WAYPOINT:
            raise ValueError("Certified hardware requires WayPoint")
        if backend == BACKEND_SERVO_ESJ:
            # PushServoEsJ: 6n → 20007; 7th=0 and 7th=0.02 → 20006.
            node.get_logger().error(
                "[huayan] execution_backend=%s rejected; this cell is waypoint-only"
                % backend
            )
            backend = BACKEND_WAYPOINT
        if backend not in (BACKEND_WAYPOINT, BACKEND_SERVO_J):
            raise ValueError(
                "execution_backend must be 'waypoint' or 'servo_j'"
            )
        self._execution_backend = backend
        self._poll_interval_s = float(poll_interval_s)
        self._blend_start_timeout_s = float(blend_start_timeout_s)
        self._stop_callback = stop_callback
        self._stop_sequence = 0
        self._stop_lock = threading.Lock()
        self._fault_latched = False
        self._goal_id = ""
        self.last_stop: Optional[StopReceipt] = None
        self._limits: Optional[profile.ControllerLimits] = None
        self.last_error_string = ""
        self.last_preflight_reason = ""
        self.command_log: List[dict] = []

        self._cps = None          # CPSClient instance (imported lazily)
        self._state = ConnectionState.DISCONNECTED
        self._state_lock = threading.Lock()
        self._monitor_only = False
        self._current_positions_deg: List[float] = [0.0] * 6
        self._current_velocities_deg: List[float] = [0.0] * 6
        self._current_accelerations_deg: List[float] = [0.0] * 6
        self._current_jerk_deg: List[float] = [0.0] * 6
        self._current_currents_a: List[float] = []
        self._command_positions_deg: List[float] = []
        self._cps_velocities_deg: Optional[List[float]] = None
        self._current_tcp_mm_deg: List[float] = [0.0] * 6
        self._vel_source: str = "none"
        self._acc_source: str = "none"
        self._jerk_source: str = "none"
        self._cmd_velocities_deg: Optional[List[float]] = None
        self._cmd_currents_a: Optional[List[float]] = None
        self._cmd_vel_source: str = "none"
        self._cmd_cur_source: str = "none"
        self._sdk_missing_warned: set = set()
        self.last_derivative_dt_s: float = 0.0
        self._last_refresh_mono: float = 0.0
        self.last_refresh_dt_s: float = 0.0
        self.last_sample_mono: float = 0.0
        self.last_acs_ok: bool = False
        self.last_tcp_ok: bool = False
        self.last_vel_cps_ok: bool = False
        self.last_cur_ok: bool = False
        self.last_cmd_ok: bool = False
        self.last_cmd_vel_ok: bool = False
        self.last_cmd_cur_ok: bool = False
        self._vacuum_lock = threading.Lock()
        self.vacuum_sample = VacuumAcquisition(uuid.uuid4().hex)
        self._commanded_do = {}
        self.vacuum_io_kind: str = "box"
        self.vacuum_di_bit: int = 0
        self.vacuum_do0_bit: int = 0
        self.vacuum_do1_bit: int = 1
        self._refresh_n: int = 0
        self._fault_mono: float = 0.0
        self._fault_cache = None
        self._fault_error_code = None
        self._fault_error_text = ""
        self._controller_max_velocity_deg = None
        self._controller_max_acceleration_deg = None
        self._controller_max_jerk_deg: Optional[List[float]] = None

    # ------------------------------------------------------------------
    # State helpers
    # ------------------------------------------------------------------

    @property
    def motion_blocked(self) -> bool:
        with self._state_lock:
            return self._fault_latched or self._state == ConnectionState.STOPPING

    @property
    def profile_digest(self) -> str:
        limits = self._limits
        if limits is None:
            return ""
        return limits.profile_digest(
            default_velocity=self._default_vel, max_velocity=self._max_vel,
            acceleration=self._command_accel, fraction=self._controller_limit_fraction,
            backend=self._execution_backend, strict=self.authorization is not None,
            goal_tolerances_deg=self._goal_tolerances_deg)

    @property
    def is_ready(self) -> bool:
        with self._state_lock:
            return self._state == ConnectionState.READY and not self._fault_latched

    def _issue_motion(self, fn, *args):
        # Serialize the final authorization check and SDK write against the
        # STOPPING transition, including ServoJ reinitialization.
        with self._state_lock:
            if self._state != ConnectionState.EXECUTING or self._fault_latched:
                raise RuntimeError("motion authorization lost")
            return fn(self._cps, *args)

    def _set_state(self, state: ConnectionState) -> None:
        with self._state_lock:
            if (self._fault_latched or self._state == ConnectionState.STOPPING) and state in (
                    ConnectionState.READY, ConnectionState.EXECUTING, ConnectionState.CONNECTING):
                raise RuntimeError("controller stop latched")
            self._state = state
        self._node.get_logger().info(f'[huayan] State → {state.name}')

    # ------------------------------------------------------------------
    # Connection lifecycle
    # ------------------------------------------------------------------

    def connect(self, monitor_only: bool = False) -> bool:
        """
        Establish connection.

        monitor_only=True only opens the CPS TCP session and reads state.
        It does not electrify, reset, or enable the servo — use that for
        bag recording. Full connect() is required before FollowJointTrajectory.
        """
        if self.motion_blocked or self._state == ConnectionState.EXECUTING:
            return False
        self._goal_id = ""
        self._monitor_only = monitor_only
        self._set_state(ConnectionState.CONNECTING)
        with self._vacuum_lock:
            self.vacuum_sample = VacuumAcquisition(uuid.uuid4().hex)
        if self._cps is None:
            try:
                self._cps = self._import_cps()
            except ImportError as exc:
                self._node.get_logger().error(
                    f'[huayan] Cannot import CPS SDK: {exc}\n'
                    'Ensure CPS_python3_Linux.so is on PYTHONPATH.'
                )
                self._set_state(ConnectionState.ERROR)
                return False

        ok = self._do_connect_monitor() if monitor_only else self._do_connect()
        if not ok:
            self._set_state(ConnectionState.ERROR)
            return False

        self._set_state(ConnectionState.READY)
        return True

    def disconnect(self) -> None:
        """Drop the TCP session. Default leaves 48 V on (no BlackOut)."""
        if self._cps is None:
            return
        try:
            self._node.get_logger().info('[huayan] Disconnecting...')
            if not self._monitor_only:
                try:
                    if self._is_enabled():
                        self._cps.HRIF_GrpDisable(BOX_ID, RBT_ID)
                        time.sleep(0.2)
                except Exception as exc:
                    self._node.get_logger().warn(
                        '[huayan] GrpDisable on disconnect: %s' % exc)
                if self._power_off_on_disconnect:
                    self._node.get_logger().warn(
                        '[huayan] power_off_on_disconnect: HRIF_BlackOut')
                    self._cps.HRIF_BlackOut(BOX_ID)
                    time.sleep(0.3)
            self._cps.HRIF_DisConnect(BOX_ID)
        except Exception as exc:
            self._node.get_logger().warn(f'[huayan] Disconnect error: {exc}')
        finally:
            self._set_state(ConnectionState.DISCONNECTED)

    # ------------------------------------------------------------------
    # Trajectory execution
    # ------------------------------------------------------------------

    @property
    def current_positions(self) -> List[float]:
        """Current joint positions in radians (read from hardware)."""
        return [math.radians(d) for d in self._current_positions_deg]

    @property
    def current_velocities(self) -> List[float]:
        """Current joint velocities in rad/s (Huayan reports deg/s)."""
        return [math.radians(d) for d in self._current_velocities_deg]

    @property
    def current_positions_deg(self) -> List[float]:
        return list(self._current_positions_deg)

    @property
    def current_velocities_deg(self) -> List[float]:
        return list(self._current_velocities_deg)

    @property
    def current_accelerations(self) -> List[float]:
        """Joint acceleration in rad/s^2 (finite-diff of deg/s)."""
        return [math.radians(d) for d in self._current_accelerations_deg]

    @property
    def current_accelerations_deg(self) -> List[float]:
        return list(self._current_accelerations_deg)

    @property
    def current_currents(self) -> List[float]:
        """This tick's ``HRIF_ReadActJointCur`` (ampere). Empty if that call failed."""
        return list(self._current_currents_a)

    @property
    def command_positions(self) -> List[float]:
        """This tick's ``HRIF_ReadCmdJointPos`` in radians. Empty if that call failed."""
        return [math.radians(d) for d in self._command_positions_deg]

    @property
    def command_positions_deg(self) -> List[float]:
        return list(self._command_positions_deg)

    @property
    def cps_velocities_deg(self) -> Optional[List[float]]:
        """Raw ``HRIF_ReadActJointVel`` this tick, or None if the call failed."""
        if self._cps_velocities_deg is None:
            return None
        return list(self._cps_velocities_deg)

    @property
    def vel_source(self) -> str:
        """``cps``, ``finite_diff``, or ``none`` for the last velocity sample."""
        return self._vel_source

    @property
    def acc_source(self) -> str:
        """``finite_diff`` or ``none``. CPS has no joint-acceleration read."""
        return self._acc_source

    @property
    def current_jerk_deg(self) -> List[float]:
        """Joint jerk in deg/s^3. Finite difference of acceleration."""
        return list(self._current_jerk_deg)

    @property
    def current_jerk(self) -> List[float]:
        """Joint jerk in rad/s^3 from successive acceleration samples."""
        return [math.radians(v) for v in self._current_jerk_deg]

    @property
    def jerk_source(self) -> str:
        """``finite_diff`` or ``none``. CPS has no joint-jerk read."""
        return self._jerk_source

    @property
    def cmd_velocities_deg(self) -> Optional[List[float]]:
        """This tick's ``HRIF_ReadCmdJointVel`` in deg/s. None if unavailable."""
        if self._cmd_velocities_deg is None:
            return None
        return list(self._cmd_velocities_deg)

    @property
    def cmd_currents_a(self) -> Optional[List[float]]:
        """This tick's ``HRIF_ReadCmdJointCur`` in ampere. None if unavailable."""
        if self._cmd_currents_a is None:
            return None
        return list(self._cmd_currents_a)

    @property
    def cmd_vel_source(self) -> str:
        """``cps``, ``sdk_missing``, or ``none`` for the last cmd-vel read."""
        return self._cmd_vel_source

    @property
    def cmd_cur_source(self) -> str:
        """``cps``, ``sdk_missing``, or ``none`` for the last cmd-cur read."""
        return self._cmd_cur_source

    def joint_motion_dict(self) -> dict:
        """Position, velocity, acceleration, jerk, command, and controller limits."""
        fault = self.read_robot_fault()
        sample = joint_motion_sample(
            self.current_positions_deg,
            self.current_velocities_deg,
            self.current_accelerations_deg,
            self.current_jerk_deg,
            self.command_positions_deg,
            self.vel_source,
            self.acc_source,
            self.jerk_source,
            self.last_derivative_dt_s,
            self._controller_max_velocity_deg,
            self._controller_max_acceleration_deg,
            self._controller_max_jerk_deg,
            fault,
        )
        sample["profile_digest"] = self.profile_digest
        return sample

    @property
    def current_tcp_mm_deg(self) -> List[float]:
        """Actual TCP pose: x,y,z mm then Rx,Ry,Rz deg (Huayan Base)."""
        return list(self._current_tcp_mm_deg)

    @property
    def vacuum_di0(self) -> Optional[int]:
        """Box/end DI0 this tick: 1 = suction confirmed, 0 = not holding."""
        sample = self.vacuum_sample
        return sample.di0 if sample.valid else None

    @property
    def vacuum_do0(self) -> Optional[int]:
        """DO0 this tick: 1 = vacuum pump on."""
        sample = self.vacuum_sample
        return sample.do0 if sample.valid else None

    @property
    def vacuum_do1(self) -> Optional[int]:
        """DO1 this tick: 1 = de-vacuum / release."""
        sample = self.vacuum_sample
        return sample.do1 if sample.valid else None

    @property
    def last_io_ok(self) -> bool:
        return self.vacuum_sample.valid

    def set_do_bit(self, bit: int, state: int) -> Tuple[bool, str]:
        """Write one box/end DO bit. Refuses monitor-only sessions."""
        with self._vacuum_lock:
            return self._write_do_bit(int(bit), int(state))

    def _write_do_bit(self, bit: int, state: int) -> Tuple[bool, str]:
        if self._monitor_only:
            return False, "monitor_only refuses SetDO"
        if self._cps is None:
            return False, "CPS not connected"
        value = 1 if int(state) else 0
        # Do not energize against either a pending command or actual high output.
        if value == 1:
            sample = self.vacuum_sample
            if not sample.valid or not 0 <= time.time_ns() - sample.stamp_ns <= 100_000_000:
                return False, "vacuum IO unknown"
            other = self.vacuum_do1_bit if bit == self.vacuum_do0_bit else self.vacuum_do0_bit
            measured = sample.do1 if other == self.vacuum_do1_bit else sample.do0
            if measured or self._commanded_do.get(other):
                return False, "refusing DO%s=1 while DO%s=1" % (bit, other)
        try:
            if self.vacuum_io_kind == "end":
                n_ret = self._cps.HRIF_SetEndDO(
                    BOX_ID, RBT_ID, int(bit), value)
            else:
                n_ret = self._cps.HRIF_SetBoxDO(BOX_ID, int(bit), value)
        except Exception as exc:
            return False, "SetDO exception: %s" % exc
        if n_ret != 0:
            return False, self._get_error_str(n_ret)
        self._commanded_do[bit] = value
        return True, ""

    def refresh(self) -> VacuumAcquisition:
        """Return this timer's IO even if a motion poll replaces the shared cache."""
        if self._cps is None:
            return self._acquire_vacuum_io()
        try:
            return self._refresh_positions()
        except (OSError, ConnectionError):
            self.last_acs_ok = False
            return self._acquire_vacuum_io()

    def read_robot_fault(self):
        """Controller emergency-stop bit and error code, at most 10 Hz.

        ``HRIF_ReadRobotState`` index 7 is ``nEmergencyStop``. A cached
        sample can be up to 100 ms old. That is inside the 10 s / 2 s
        event window. ``GetErrorCodeStr`` runs only when the code is
        non-zero and has changed.
        """
        now = time.monotonic()
        if now - self._fault_mono < 0.1:
            return self._fault_cache
        self._fault_mono = now
        if self._cps is None:
            self._fault_cache = None
            return None
        result = []
        try:
            n_ret = self._cps.HRIF_ReadRobotState(BOX_ID, RBT_ID, result)
        except Exception:
            self._fault_cache = None
            return None
        if n_ret != 0:
            self._fault_cache = None
            return None
        # Recorder-only sessions must never issue commands. Executor telemetry
        # can observe a transient guard trip between two motion polls.
        observed = parse_robot_state(result)
        if (observed and observed.fault and not getattr(self, "_monitor_only", True)
                and self._state in (ConnectionState.READY, ConnectionState.EXECUTING,
                                    ConnectionState.STOPPED)):
            self._safe_stop("controller fault observed", fault=True)
        error_code = 0
        if len(result) > 3:
            try:
                error_code = int(float(result[3]))
            except (TypeError, ValueError):
                error_code = 0
        if error_code == 0:
            text = ""
        elif error_code == self._fault_error_code:
            text = self._fault_error_text
        else:
            text = self._get_error_str(error_code)
            self._fault_error_code = error_code
            self._fault_error_text = text
        fsm_id, fsm_desc = self._read_fsm()
        self._fault_cache = fault_dict_from_reads(result, fsm_id, fsm_desc, text)
        return self._fault_cache

    @property
    def joint_limits_deg(self):
        return self._limits.joint_limits_deg if self._limits else self.JOINT_LIMITS_DEG

    def validate_trajectory(self, trajectory) -> Optional[str]:
        return profile.validate_trajectory(trajectory, self.joint_limits_deg)

    def validate_servo_j_path(self, joint_path_deg) -> Optional[str]:
        try:
            return profile.validate_joints_deg(joint_path_deg, self.joint_limits_deg)
        except (TypeError, ValueError, OverflowError):
            return "Malformed ServoJ path"

    def _invalid(self, reason):
        self._goal_id = ""
        self.last_preflight_reason = reason
        self.last_error_string = f"{PREFLIGHT_FAILED_LOG}: {reason}"
        self._node.get_logger().error(f"[huayan] {self.last_error_string}")
        return RESULT_INVALID_GOAL

    def _command_limits(self):
        if self._limits is None:
            raise ValueError("controller limits unavailable")
        if not math.isfinite(self._default_vel) or self._default_vel <= 0:
            raise ValueError("invalid default velocity")
        return safe_waypoint_profile(
            self._max_vel, self._command_accel, self._max_vel,
            self._limits.vel_deg, self._limits.acc_deg, self._controller_limit_fraction)

    def check_motion_ready(self) -> bool:
        """Require a fresh idle controller before accepting a hardware goal."""
        if not self.is_ready or self._monitor_only or not self._limits:
            return False
        try:
            self._command_limits()
        except ValueError as exc:
            self._invalid(str(exc))
            return False
        state = self._read_robot_state()
        if state is None or not state.motion_allowed or state.moving:
            self._safe_stop("unsafe controller at goal admission", fault=True)
            return False
        return self.is_ready

    def _fail_motion(self, reason):
        self.last_error_string = reason
        self._node.get_logger().error(f"[huayan] {reason}")
        if not self.motion_blocked:
            self._safe_stop(reason, fault=True)
        return RESULT_ERROR

    def _cancel_motion(self, goal_id=None):
        if goal_id is not None:
            self._goal_id = goal_id
        receipt = self._safe_stop("cancel requested")
        if receipt.stop_confirmed and not receipt.fault_latched and not self.motion_blocked:
            return RESULT_PREEMPTED
        return RESULT_ERROR

    def execute_servo_j_path(
        self,
        joint_path_deg,
        feedback_fn: Callable[[List[float]], None],
        cancel_flag: threading.Event,
        servo_time: float = 0.02,
        lookahead_time: float = 0.1,
        *, goal_id: str = "",
    ) -> int:
        """Bound the entire absolute grid, including entry and final hold."""
        if self.authorization is not None:
            return RESULT_INVALID_GOAL
        if self._monitor_only or self.motion_blocked or self._state == ConnectionState.EXECUTING:
            return RESULT_ERROR
        self._goal_id = goal_id
        self.last_error_string = self.last_preflight_reason = ""
        error = self.validate_servo_j_path(joint_path_deg)
        if error:
            return self._invalid(error)
        if not all(math.isfinite(x) and x > 0 for x in (servo_time, lookahead_time)):
            return self._invalid("invalid ServoJ timing")
        try:
            self._command_limits()
        except ValueError as exc:
            return self._invalid(str(exc))
        if not self._ensure_connected():
            return RESULT_ERROR
        try:
            cap, accel = self._command_limits()
        except ValueError as exc:
            return self._invalid(str(exc))
        try:
            _, start = self._read_joint_sample()
        except Exception as exc:
            return self._fail_motion(f"Missing initial ACS: {exc}")
        try:
            # The first push must also be reachable from measured rest.
            path = [start] + list(joint_path_deg)
            error = self.validate_servo_j_path(path)
            if error:
                return self._invalid(error)
            path = densify_servo_j_path(path, servo_time, cap)
            path = limit_servo_braking(path, servo_time, accel)
            path.extend([path[-1]] * servo_j_hold_count(lookahead_time, servo_time))
            error = self.validate_servo_j_path(path)
            if error:
                return self._invalid(error)
            previous_velocity = [0.] * 6
            for before, after in zip(path, path[1:]):
                velocity = [(q - p) / servo_time for p, q in zip(before, after)]
                if (max(map(abs, velocity)) > cap + 1e-9
                        or max_joint_delta_deg(velocity, previous_velocity) / servo_time > accel + 1e-8):
                    return self._invalid("ServoJ grid exceeds S20 derivative limits")
                previous_velocity = velocity
        except (ValueError, TypeError) as exc:
            return self._invalid(str(exc))

        fsm, desc = self._read_fsm()
        if fsm != FSM_STANDBY:
            return self._fail_motion(f"ServoJ requires StandBy, got FSM {fsm} ({desc})")
        self._set_state(ConnectionState.EXECUTING)
        try:
            if cancel_flag.is_set():
                return self._cancel_motion()
            self._open_servo_j(servo_time, lookahead_time, cancel_flag)
            for index, joints in enumerate(path):
                if index and cancel_flag.wait(servo_time):
                    return self._cancel_motion()
                state = self._read_robot_state()
                if state is None or not state.motion_allowed:
                    return self._fail_motion("unsafe ServoJ state")
                if cancel_flag.is_set():
                    return self._cancel_motion()
                rc = self._issue_motion(hrif_push_servo_j, joints)
                # Only the first uninitialized Push can be retried safely.
                if rc == 40071 and index == 0 and not cancel_flag.is_set():
                    self._node.get_logger().warning("[huayan] First PushServoJ returned 40071")
                    self._open_servo_j(servo_time, lookahead_time, cancel_flag)
                    if cancel_flag.is_set():
                        return self._cancel_motion()
                    rc = self._issue_motion(hrif_push_servo_j, joints)
                if rc != 0:
                    return self._fail_motion(f"HRIF_PushServoJ {index} failed (code {rc})")
                _, actual = self._read_joint_sample()
                feedback_fn([math.radians(q) for q in actual])
            if cancel_flag.is_set():
                return self._cancel_motion()
            state = self._read_robot_state()
            if (state is None or not state.motion_allowed or state.moving
                    or not state.in_actual_pose or self._read_fsm()[0] != FSM_STANDBY):
                return self._fail_motion("ServoJ completion unconfirmed")
        except Exception as exc:
            return self._fail_motion(f"ServoJ exception: {exc}")
        if self.motion_blocked:
            return RESULT_ERROR
        self._goal_id = ""
        self._set_state(ConnectionState.READY)
        return RESULT_SUCCESSFUL

    def _open_servo_j(self, servo_time, lookahead_time, cancel_flag):
        state = self._read_robot_state()
        if state is None or not state.motion_allowed or state.moving:
            raise RuntimeError("unsafe StartServo state")
        if cancel_flag.is_set():
            return
        rc = self._issue_motion(hrif_start_servo, servo_time, lookahead_time)
        if rc != 0:
            raise RuntimeError(f"HRIF_StartServo failed (code {rc})")
        if not cancel_flag.is_set():
            rc = self._issue_motion(hrif_init_servo_esj)
            if rc != 0:
                raise RuntimeError(f"HRIF_InitServoEsJ failed (code {rc})")

    def execute(
        self,
        trajectory,
        feedback_fn: Callable[[List[float]], None],
        cancel_flag: threading.Event,
        *, goal_id: str = "",
    ) -> int:
        """Validate all original knots and freeze all commands before MoveJ."""
        if self._monitor_only or self.motion_blocked or self._state == ConnectionState.EXECUTING:
            return RESULT_ERROR
        self._goal_id = goal_id
        self.last_error_string = self.last_preflight_reason = ""
        error = self.validate_trajectory(trajectory)
        if error:
            return self._invalid(error)
        try:
            self._command_limits()
        except ValueError as exc:
            return self._invalid(str(exc))
        strict = self.authorization is not None
        if strict:
            try:
                grant = self.authorization.begin(trajectory, goal_id, cancel_flag)
            except ValueError as exc:
                return self._invalid(str(exc))
            if cancel_flag.is_set():
                return self._cancel_motion()
            if (not self.is_ready or not self._cps.HRIF_IsConnected(BOX_ID)
                    or not self._read_controller_motion_limits()
                    or self.profile_digest != grant.profile_digest):
                return self._invalid("Certified controller session or limits changed")
        elif not self._ensure_connected():
            return RESULT_ERROR

        # The live controller envelope must still admit every original knot.
        error = self.validate_trajectory(trajectory)
        if error:
            return self._invalid(error)
        points = trajectory.points
        times = [profile.duration_to_sec(pt.time_from_start) for pt in points]
        joints = [[math.degrees(a) for a in pt.positions] for pt in points]
        try:
            _, start = self._read_joint_sample()
        except Exception as exc:
            return self._fail_motion(f"Missing initial ACS: {exc}")
        if profile.validate_joints_deg([start], self.joint_limits_deg):
            return self._fail_motion("Measured start outside S20 limits")
        kept = range(len(joints)) if strict else decimate_joint_waypoints(joints, start_deg=start)
        built = profile.build_waypoint_profiles(
            joints, times, kept, strict=strict,
            point_velocities_rad=[getattr(pt, "velocities", ()) for pt in points],
            command_acceleration_deg=self._command_accel,
            max_velocity_deg=self._max_vel, default_velocity_deg=self._default_vel,
            controller_limits=self._limits,
            controller_limit_fraction=self._controller_limit_fraction)
        if built.reason:
            return self._invalid(built.reason)

        self._set_state(ConnectionState.EXECUTING)
        try:
            for k, cmd in enumerate(built.commands):
                state = self._read_robot_state()
                if state is None or not state.motion_allowed or (k == 0 and state.moving):
                    return self._fail_motion("unsafe state before WayPoint")
                if k:
                    _, start = self._read_joint_sample()
                self._node.get_logger().info(
                    f"[huayan] WP {cmd.index} {cmd.joints_deg} vel={cmd.vel_deg} "
                    f"acc={cmd.accel_deg} radius={cmd.radius_mm} profile={self.profile_digest}")
                if cancel_flag.is_set():
                    return self._cancel_motion()
                if strict and (self.profile_digest != grant.profile_digest or
                               self.vacuum_sample.source_instance != grant.controller_session or
                               (k == 0 and time.monotonic_ns() >= grant.expires_monotonic_ns)):
                    if k == 0:
                        return self._fail_motion("WayPoint authorization expired or changed")
                    return self._fail_motion("WayPoint profile changed during motion")
                rc = self._issue_motion(
                    hrif_waypoint_joint, cmd.joints_deg, cmd.vel_deg, cmd.accel_deg,
                    cmd.radius_mm, str(cmd.index))
                if rc != 0:
                    return self._fail_motion(f"HRIF_WayPoint failed (code {rc})")
                result = self._wait_for_waypoint(
                    is_last=strict or k == len(built.commands) - 1, feedback_fn=feedback_fn,
                    goal_tolerances=self._goal_tolerances_deg if k == len(built.commands) - 1 else None,
                    cancel_flag=cancel_flag, start=start, target=cmd.joints_deg)
                if result != RESULT_SUCCESSFUL:
                    return result
        except Exception as exc:
            return self._fail_motion(f"WayPoint exception: {exc}")
        if self.motion_blocked:
            return RESULT_ERROR
        self._goal_id = ""
        self._set_state(ConnectionState.READY)
        return RESULT_SUCCESSFUL

    # ------------------------------------------------------------------
    # Internal helpers
    # ------------------------------------------------------------------

    def _do_connect_monitor(self) -> bool:
        """TCP + box session only. Does not enable the servo."""
        log = self._node.get_logger()
        log.info(
            f'[huayan] Monitor connect {self._ip}:{self._port} '
            '(no electrify / enable)'
        )
        nRet = self._cps.HRIF_Connect(BOX_ID, self._ip, self._port)
        if nRet != 0:
            log.error(f'[huayan] HRIF_Connect failed: {self._get_error_str(nRet)}')
            return False
        nRet = self._cps.HRIF_Connect2Box(BOX_ID)
        if nRet != 0:
            log.warn(
                f'[huayan] HRIF_Connect2Box failed: {self._get_error_str(nRet)}; '
                'continuing with TCP session only'
            )
        self._refresh_positions()
        self._read_controller_motion_limits()
        log.info(
            '[huayan] Monitor ready. q_deg=%s'
            % [round(v, 2) for v in self._current_positions_deg]
        )
        return True

    def _do_connect(self) -> bool:
        """Low-level connection sequence. Returns True on success.

        The cell is often already in StandBy (FSM 33): ConnectToBox /
        Electrify then refuse with 20018. Treat those as already-done.
        Do not GrpReset a standing arm.
        """
        if self.motion_blocked:
            return False
        log = self._node.get_logger()

        if not self._cps.HRIF_IsConnected(BOX_ID):
            log.info(f'[huayan] Connecting to {self._ip}:{self._port}...')
            nRet = self._cps.HRIF_Connect(BOX_ID, self._ip, self._port)
            if nRet != 0:
                log.error(
                    f'[huayan] HRIF_Connect failed: {self._get_error_str(nRet)}')
                return False
        else:
            log.info('[huayan] TCP already up; continuing enable sequence')

        fsm_id, fsm_desc = self._read_fsm()
        if fsm_id is not None:
            log.info('[huayan] Current robot FSM: %s (%s)' % (fsm_id, fsm_desc))
        if fsm_id in (FSM_ESTOP, FSM_ERROR, FSM_COLLISION_STOP):
            self._safe_stop("controller fault during connect", fault=True)
            log.error(
                '[huayan] Robot is in fault/e-stop (%s). Clear it on the pendant.'
                % fsm_id)
            return False

        if not self._cps_step(
                'HRIF_Connect2Box',
                lambda: self._cps.HRIF_Connect2Box(BOX_ID),
                connect2box_allow_refuse(fsm_id)):
            return False

        if not self._cps_step(
                'HRIF_Electrify',
                lambda: self._cps.HRIF_Electrify(BOX_ID),
                electrify_allow_refuse(fsm_id)):
            return False

        if fsm_id in (FSM_BLACKOUTING, FSM_BLACKOUT, FSM_ELECTRIFYING):
            log.info('[huayan] Waiting for controller to start...')
            if not self._wait_controller_started():
                return False
            fsm_id, fsm_desc = self._read_fsm()
            if fsm_id is not None:
                log.info(
                    '[huayan] Robot FSM after power-up: %s (%s)'
                    % (fsm_id, fsm_desc))

        allow_controller = (
            electrify_allow_refuse(fsm_id) or self._controller_started())
        if not self._cps_step(
                'HRIF_Connect2Controller',
                lambda: self._cps.HRIF_Connect2Controller(BOX_ID),
                allow_controller):
            return False

        if not already_motion_ready(fsm_id) and not self._controller_started():
            log.info('[huayan] Waiting for controller to start...')
            if not self._wait_controller_started():
                return False

        state = self._read_robot_state()
        if state is None or state.fault or state.pause or state.moving or not state.connected:
            self._safe_stop("controller fault during connect", fault=True)
            log.error("[huayan] Missing or unsafe robot state, refusing enable")
            return False
        if not self._read_controller_motion_limits():
            return False
        if not state.enabled:
            if self.motion_blocked:
                return False
            # 20018 is OK if enable raced with the FSM read (already StandBy).
            if not self._cps_step(
                    'HRIF_GrpEnable',
                    lambda: self._cps.HRIF_GrpEnable(BOX_ID, RBT_ID),
                    True):
                return False
            time.sleep(0.5)

        state = self._read_robot_state()
        if state is None or not state.motion_allowed or state.moving:
            self._safe_stop("controller failed readiness check", fault=True)
            return False
        self._refresh_positions()
        log.info('[huayan] Robot ready.')
        return True

    def _read_controller_motion_limits(self) -> bool:
        """Invalidate the previous session before freezing fresh readbacks."""
        self._limits = None
        log = self._node.get_logger()
        version = []
        try:
            n_ver = self._cps.HRIF_ReadVersion(BOX_ID, RBT_ID, version)
        except Exception:
            n_ver = 1
        if n_ver == 0 and version:
            log.info('[huayan] CPS versions: %s' % list(version))
        self._controller_max_velocity_deg = read_positive_joint_limits(
            self._cps, 'HRIF_ReadJointMaxVel',
        )
        self._controller_max_acceleration_deg = read_positive_joint_limits(
            self._cps, 'HRIF_ReadJointMaxAcc',
        )
        self._controller_max_jerk_deg = read_positive_joint_limits(
            self._cps, 'HRIF_ReadJointMaxJerk',
        )
        try:
            row = []
            if self._cps.HRIF_ReadMaxRange(BOX_ID, RBT_ID, row) != 0:
                raise ValueError("HRIF_ReadMaxRange failed")
            limits = profile.ControllerLimits(
                self._controller_max_velocity_deg, self._controller_max_acceleration_deg,
                profile.intersect_joint_limits_deg(row), version if n_ver == 0 else ())
            self._controller_max_velocity_deg = limits.vel_deg
            self._controller_max_acceleration_deg = limits.acc_deg
            self._limits = limits
            log.info(f"[huayan] S20 motion profile {self.profile_digest}")
        except Exception as exc:
            self._limits = None
            log.warn(f"[huayan] Refusing motion without valid controller limits: {exc}")
            return False
        log.info(
            '[huayan] Controller limits vel=%s deg/s acc=%s deg/s^2 jerk=%s '
            'command_fraction=%.3f'
            % (
                [round(v, 3) for v in self._controller_max_velocity_deg],
                [round(v, 3) for v in self._controller_max_acceleration_deg],
                None if self._controller_max_jerk_deg is None else
                [round(v, 3) for v in self._controller_max_jerk_deg],
                self._controller_limit_fraction,
            )
        )
        if self._controller_max_jerk_deg is None:
            log.warn(
                '[huayan] Controller jerk limits unavailable; continuing '
                'because HRIF_WayPoint does not command jerk'
            )
        return True

    def _cps_step(self, name, fn, allow_refuse: bool) -> bool:
        n_ret = fn()
        if cps_step_ok(n_ret, allow_refuse):
            if n_ret != 0:
                self._node.get_logger().info(
                    '[huayan] %s skipped: %s' % (name, self._get_error_str(n_ret)))
            return True
        self._node.get_logger().error(
            '[huayan] %s failed: %s' % (name, self._get_error_str(n_ret)))
        return False

    def _read_fsm(self):
        result = []
        try:
            n_ret = self._cps.HRIF_ReadCurFSM(BOX_ID, RBT_ID, result)
        except Exception:
            return None, None
        if n_ret != 0 or not result:
            return None, None
        try:
            fsm_id = int(result[0])
        except (TypeError, ValueError):
            return None, result[0]
        desc = result[1] if len(result) > 1 else str(result[0])
        return fsm_id, desc

    def _controller_started(self) -> bool:
        result = []
        try:
            n_ret = self._cps.HRIF_IsControllerStarted(BOX_ID, result)
        except Exception:
            return False
        return n_ret == 0 and result and str(result[0]) == '1'

    def _read_robot_state(self) -> Optional[RobotState]:
        row = []
        try:
            if self._cps.HRIF_ReadRobotState(BOX_ID, RBT_ID, row) == 0:
                return parse_robot_state(row)
        except Exception:
            pass
        return None

    def _read_joint_sample(self):
        """Read ACS directly, independent of the reentrant telemetry cache."""
        row = []
        if self._cps.HRIF_ReadActPos(BOX_ID, RBT_ID, row) != 0:
            raise ValueError("HRIF_ReadActPos failed")
        stamp = time.monotonic_ns()
        joints = acs_from_read_act_pos(row)
        if joints is None or not all(map(math.isfinite, joints)):
            raise ValueError("invalid measured joint positions")
        return stamp, joints

    def _is_enabled(self) -> bool:
        state = self._read_robot_state()
        return state is not None and state.enabled

    def _wait_controller_started(self) -> bool:
        deadline = time.monotonic() + CONTROLLER_START_TIMEOUT_S
        while time.monotonic() < deadline:
            if self._controller_started():
                return True
            fsm_id, _ = self._read_fsm()
            if fsm_id in (FSM_ESTOP, FSM_ERROR, FSM_COLLISION_STOP):
                self._safe_stop("controller fault during startup", fault=True)
                self._node.get_logger().error(
                    '[huayan] fault/e-stop while waiting for controller (%s)'
                    % fsm_id)
                return False
            time.sleep(0.5)
        self._node.get_logger().error(
            '[huayan] Controller did not start within timeout.')
        return False

    def _ensure_connected(self) -> bool:
        """
        Check connection health; reconnect with backoff if needed.
        Returns True when ready, False after exhausting retries.
        """
        if (self._cps is None or self.motion_blocked
                or self._state == ConnectionState.EXECUTING):
            return False

        tcp_up = False
        try:
            tcp_up = bool(self._cps.HRIF_IsConnected(BOX_ID))
        except Exception:
            tcp_up = False
        if self.is_ready and tcp_up:
            return True
        if tcp_up:
            self._node.get_logger().warn(
                '[huayan] TCP up but not READY; retrying enable sequence')
            if self._do_connect():
                self._set_state(ConnectionState.READY)
                return True
            self._set_state(ConnectionState.ERROR)
            return False

        self._node.get_logger().warn('[huayan] Connection lost. Attempting reconnect...')
        for attempt in range(1, MAX_RECONNECT_RETRIES + 1):
            wait = 2 ** attempt
            self._node.get_logger().info(
                f'[huayan] Reconnect attempt {attempt}/{MAX_RECONNECT_RETRIES} '
                f'in {wait}s...'
            )
            time.sleep(wait)
            if self.motion_blocked:
                return False
            if self._do_connect():
                self._set_state(ConnectionState.READY)
                return True

        self._node.get_logger().error('[huayan] Reconnect failed after all retries.')
        self._set_state(ConnectionState.ERROR)
        return False

    def _wait_for_waypoint(self, is_last, feedback_fn, cancel_flag, *, start, target,
                           goal_tolerances=None):
        """Require measured progress and a fresh, consistent controller completion."""
        initial = max_joint_delta_deg(start, target)
        saw_busy = False
        progressed = is_last and initial <= 1e-4  # final hold at the current pose
        deadline = time.monotonic() + self._blend_start_timeout_s
        method = "HRIF_IsMotionDone" if is_last else "HRIF_IsBlendingDone"
        while True:
            if self.motion_blocked:
                return RESULT_ERROR
            if cancel_flag.is_set():
                return self._cancel_motion()
            result = []
            rc = getattr(self._cps, method)(BOX_ID, RBT_ID, result)
            if rc != 0 or len(result) != 1 or type(result[0]) is not bool:
                detail = f"code {rc}" if rc else f"malformed success payload {result!r}"
                return self._fail_motion(f"{method} failed ({detail})")
            state = self._read_robot_state()
            if state is None or not state.motion_allowed:
                return self._fail_motion("invalid or unsafe WayPoint robot state")
            _, actual = self._read_joint_sample()
            feedback_fn([math.radians(q) for q in actual])
            if cancel_flag.is_set():
                return self._cancel_motion()
            remaining = max_joint_delta_deg(actual, target)
            progressed |= remaining < initial - 1e-4
            saw_busy |= not result[0] or not state.blending_done
            if progressed and result[0] and state.blending_done:
                if is_last and not state.moving and state.in_actual_pose:
                    if goal_tolerances is not None and not all(
                            abs(q - expected) <= limit
                            for q, expected, limit in zip(actual, target, goal_tolerances, strict=True)):
                        return self._fail_motion("CPS endpoint outside controller goal tolerance")
                    return RESULT_SUCCESSFUL
                if not is_last and (saw_busy or remaining <= 1e-4):
                    return RESULT_SUCCESSFUL
            if time.monotonic() >= deadline and not (progressed and saw_busy):
                return self._fail_motion(f"{method} without measured progress and completion")
            cancel_flag.wait(self._poll_interval_s)

    def _refresh_positions(self) -> VacuumAcquisition:
        """One complete CPS snapshot. Never reuse a stale field under a new stamp.

        ``HRIF_ReadActPos`` is one packet (ACS + the pose slice SDK uses as TCP).
        Vel / current / cmd ACS are extra RTTs on the same tick so the bag has
        the controller's own values, not held-over samples from earlier ticks.
        """
        t0 = time.monotonic()
        dt = t0 - self._last_refresh_mono if self._last_refresh_mono else 0.0
        self.last_derivative_dt_s = dt
        prev = list(self._current_positions_deg)
        prev_vel = list(self._current_velocities_deg)
        prev_acc = list(self._current_accelerations_deg)
        prev_acc_valid = self._acc_source == "finite_diff"
        self._refresh_n += 1
        self.last_acs_ok = False
        self.last_tcp_ok = False
        self.last_vel_cps_ok = False
        self.last_cur_ok = False
        self.last_cmd_ok = False
        self.last_cmd_vel_ok = False
        self.last_cmd_cur_ok = False
        self._cmd_velocities_deg = None
        self._cmd_currents_a = None
        self._cmd_vel_source = "none"
        self._cmd_cur_source = "none"
        self._cps_velocities_deg = None
        self._current_currents_a = []
        self._command_positions_deg = []

        pose = []
        n_pose = self._cps.HRIF_ReadActPos(BOX_ID, RBT_ID, pose)
        self.last_sample_mono = time.monotonic()
        parsed = acs_from_read_act_pos(pose) if n_pose == 0 else None
        tcp = tcp_from_read_act_pos(pose) if n_pose == 0 else None
        if parsed is None:
            result = []
            n_acs = self._cps.HRIF_ReadActJointPos(BOX_ID, RBT_ID, result)
            parsed = as_float_list(result, 6) if n_acs == 0 else None
        if parsed is None:
            sample = self._acquire_vacuum_io()
            self.last_refresh_dt_s = time.monotonic() - t0
            return sample
        self._current_positions_deg = parsed
        self.last_acs_ok = True
        if tcp is not None:
            self._current_tcp_mm_deg = tcp
            self.last_tcp_ok = True

        vel = []
        nRet = self._cps.HRIF_ReadActJointVel(BOX_ID, RBT_ID, vel)
        parsed_vel = as_float_list(vel, 6) if nRet == 0 else None
        self._cps_velocities_deg = parsed_vel
        self.last_vel_cps_ok = parsed_vel is not None
        fd = finite_diff_deg_s(prev, self._current_positions_deg, dt)
        moved = joints_moved_deg(prev, self._current_positions_deg)
        chosen, src = choose_joint_vel_deg(parsed_vel, fd, moved)
        if chosen is not None:
            self._current_velocities_deg = chosen
            self._vel_source = src
        else:
            self._current_velocities_deg = [0.0] * 6
            self._vel_source = "none"

        acc, jerk, acc_source, jerk_source = next_acc_and_jerk(
            prev_vel,
            self._current_velocities_deg,
            prev_acc,
            prev_acc_valid,
            dt,
        )
        self._current_accelerations_deg = acc
        self._current_jerk_deg = jerk
        self._acc_source = acc_source
        self._jerk_source = jerk_source

        cur = []
        nRet = self._cps.HRIF_ReadActJointCur(BOX_ID, RBT_ID, cur)
        parsed_cur = as_float_list(cur, 6) if nRet == 0 else None
        if parsed_cur is not None:
            self._current_currents_a = parsed_cur
            self.last_cur_ok = True

        cmd = []
        n_cmd = self._cps.HRIF_ReadCmdJointPos(BOX_ID, RBT_ID, cmd)
        parsed_cmd = as_float_list(cmd, 6) if n_cmd == 0 else None
        if parsed_cmd is not None:
            self._command_positions_deg = parsed_cmd
            self.last_cmd_ok = True

        if self._monitor_only:
            self._read_cmd_telemetry()

        sample = self._acquire_vacuum_io()
        self.last_refresh_dt_s = time.monotonic() - t0
        self._last_refresh_mono = t0
        return sample

    def _read_cmd_telemetry(self) -> None:
        """Monitor-only command vel/current reads for the telemetry bag.

        Two extra RTTs the motion path never pays. A missing SDK method or
        a non-zero return marks the field unavailable for this tick —
        nothing is held over from the previous frame.
        """
        self._cmd_velocities_deg, self._cmd_vel_source = self._read_cmd_field(
            "HRIF_ReadCmdJointVel",
        )
        self.last_cmd_vel_ok = self._cmd_velocities_deg is not None
        self._cmd_currents_a, self._cmd_cur_source = self._read_cmd_field(
            "HRIF_ReadCmdJointCur",
        )
        self.last_cmd_cur_ok = self._cmd_currents_a is not None

    def _read_cmd_field(self, method_name: str) -> Tuple[Optional[List[float]], str]:
        """One SDK read: (values, source). (None, source) when unavailable."""
        read = getattr(self._cps, method_name, None)
        if read is None:
            self._warn_sdk_missing(method_name)
            return None, "sdk_missing"
        result = []
        try:
            n_ret = read(BOX_ID, RBT_ID, result)
        except Exception:
            return None, "none"
        parsed = as_float_list(result, 6) if n_ret == 0 else None
        if parsed is None or not all(map(math.isfinite, parsed)):
            return None, "none"
        return parsed, "cps"

    def _warn_sdk_missing(self, method_name: str) -> None:
        if method_name in self._sdk_missing_warned:
            return
        self._sdk_missing_warned.add(method_name)
        self._node.get_logger().warn(
            f'[huayan] {method_name} not in this CPS SDK; '
            'command telemetry stays unavailable'
        )

    def _acquire_vacuum_io(self) -> VacuumAcquisition:
        # No SetDO can split these three SDK reads. Stamp the oldest read,
        # then replace the entire immutable observation in one assignment.
        with self._vacuum_lock:
            previous = self.vacuum_sample
            identity = (previous.source_instance, previous.sequence + 1, time.time_ns())
            try:
                if self._cps is None:
                    raise ConnectionError("CPS not connected")
                bits = (self._read_di_bit(self.vacuum_di_bit),
                        self._read_do_bit(self.vacuum_do0_bit),
                        self._read_do_bit(self.vacuum_do1_bit))
                missing = [name for name, bit in zip(("DI0", "DO0", "DO1"), bits)
                           if bit is None]
                if missing:
                    raise ValueError("invalid read: " + ", ".join(missing))
                sample = VacuumAcquisition(*identity, True, *bits, reason="")
            except Exception as exc:
                sample = VacuumAcquisition(*identity, reason="CPS IO: %s" % exc)
            self.vacuum_sample = sample
            return sample

    def _read_di_bit(self, bit: int) -> Optional[int]:
        result = []
        if self.vacuum_io_kind == "end":
            n_ret = self._cps.HRIF_ReadEndDI(BOX_ID, RBT_ID, int(bit), result)
        else:
            n_ret = self._cps.HRIF_ReadBoxDI(BOX_ID, int(bit), result)
        return as_bit(result) if n_ret == 0 and len(result) == 1 else None

    def _read_do_bit(self, bit: int) -> Optional[int]:
        result = []
        if self.vacuum_io_kind == "end":
            n_ret = self._cps.HRIF_ReadEndDO(BOX_ID, RBT_ID, int(bit), result)
        else:
            n_ret = self._cps.HRIF_ReadBoxDO(BOX_ID, int(bit), result)
        return as_bit(result) if n_ret == 0 and len(result) == 1 else None

    def _safe_stop(self, reason="stop requested", *, fault=False) -> StopReceipt:
        """Share one receipt across concurrent fault and cancellation paths."""
        with self._stop_lock:
            if self._fault_latched and self.last_stop is not None:
                return self.last_stop
            return self._verify_stop(reason, fault)

    def _collect_stop_evidence(self, probe, deadline):
        try:
            rc = self._cps.HRIF_GrpStop(BOX_ID, RBT_ID)
            probe.acquired_ns = time.time_ns()
            if type(rc) is int and -(2**31) <= rc < 2**31:
                probe.code = rc
            window = _StandstillWindow()
            while time.monotonic() < deadline:
                tick = time.monotonic()
                state = probe.state = self._read_robot_state()
                if state is None or not state.connected:
                    probe.detail = "invalid or disconnected ReadRobotState"
                    return
                if state.fault:
                    probe.detail = f"controller safety fault (code {state.error_code})"
                    return
                if probe.code != 0:
                    probe.detail = f"GrpStop returned {probe.code}"
                    return
                if state.moving:
                    window = _StandstillWindow()
                else:
                    stamp, joints = self._read_joint_sample()
                    now = time.monotonic_ns()
                    if not 0 <= now - stamp <= MAX_SAMPLE_GAP_NS:
                        raise ValueError("stale joint sample")
                    if window.observe(stamp, joints) and time.monotonic() <= deadline:
                        probe.still = True
                        probe.detail = "standstill verified"
                        return
                if tick + STOP_POLL_S >= deadline:
                    return
                time.sleep(max(0., tick + STOP_POLL_S - time.monotonic()))
        except Exception as exc:
            probe.acquired_ns = probe.acquired_ns or time.time_ns()
            probe.detail = f"stop verification error: {exc}"

    def _verify_stop(self, reason, fault):
        with self._state_lock:
            self._state = ConnectionState.STOPPING
            self._stop_sequence += 1
            sequence, goal_id = self._stop_sequence, self._goal_id
            fault = fault or self._fault_latched
            self._fault_latched = True

        # A single vendor socket call can block longer than the diagnostic
        # window. A late worker has no authority to change the latch or receipt.
        deadline = time.monotonic() + STOP_TIMEOUT_S
        probe = _StopProbe()
        worker = threading.Thread(target=self._collect_stop_evidence,
                                  args=(probe, deadline), daemon=True)
        try:
            worker.start()
            worker.join(max(0., deadline - time.monotonic()))
            if worker.is_alive():
                probe = _StopProbe(probe.code, probe.acquired_ns)
        except RuntimeError as exc:
            probe = _StopProbe(detail=f"stop verification unavailable: {exc}")
        state = probe.state
        confirmed = (probe.still and probe.code == 0 and state is not None
                     and state.connected and not state.moving and not state.fault)
        receipt = StopReceipt(
            goal_id, sequence, probe.acquired_ns or time.time_ns(), probe.code,
            state, probe.still, confirmed, fault or not confirmed, f"{reason}: {probe.detail}")
        # Keep admission locked through publication. A failed handoff must
        # never produce a successful cancellation action result.
        if self._stop_callback:
            try:
                self._stop_callback(receipt)
            except Exception as exc:
                receipt = replace(receipt, fault_latched=True,
                                  reason=f"{receipt.reason}, receipt publication failed: {exc}")
        with self._state_lock:
            self.last_stop = receipt
            self._fault_latched = receipt.fault_latched
            self._state = ConnectionState.ERROR if receipt.fault_latched else ConnectionState.STOPPED
            self._goal_id = ""
        if receipt.fault_latched:
            self.last_error_string = receipt.reason
            self._node.get_logger().error(f"[huayan] Motion locked: {receipt.reason}")
        return receipt

    def _get_error_str(self, code: int) -> str:
        """Return human-readable description for an HRIF error code."""
        try:
            result = []
            self._cps.HRIF_GetErrorCodeStr(BOX_ID, code, result)
            if result:
                return result[0]
        except Exception:
            pass
        return f'(unknown error {code})'

    @staticmethod
    def _import_cps():
        """
        Lazily import the CPSClient class from the Huayan SDK.

        The SDK .so file must be on sys.path / PYTHONPATH.  We rename
        CPS_python3_Linux.so → CPS.so (or CPS.pyd on Windows) as per the
        official documentation so the import works as `from CPS import CPSClient`.
        """
        import os
        import sys
        from pathlib import Path

        candidates = []
        if os.environ.get("HUAYAN_SDK"):
            candidates.append(Path(os.environ["HUAYAN_SDK"]))
        for part in os.environ.get("PYTHONPATH", "").split(os.pathsep):
            if part:
                candidates.append(Path(part))
        for parent in Path(__file__).resolve().parents:
            candidates.append(parent / "third_party" / "huayan" / "python_sdk")
        for cand in candidates:
            if (cand / "CPS.py").is_file():
                path = str(cand)
                if path not in sys.path:
                    sys.path.insert(0, path)
                break
        from CPS import CPSClient  # noqa: PLC0415
        return CPSClient()
