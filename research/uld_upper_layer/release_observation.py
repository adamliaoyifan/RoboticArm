"""Normalize same-step carriage telemetry; all output poses are container absolute.

The tool link is the source suction_contact_frame, unlike the arm's link6.
Joint displacement is in metres, ordered container X/Z. This input cannot be
passed off as the six-joint arm observation or a reachability certificate.
"""
from collections import deque
from copy import deepcopy
from dataclasses import dataclass
import json
import math
from pathlib import Path
import threading
import time

import numpy as np
from scipy.spatial.transform import Rotation

from physical_observation import ObservedBody, pose_matrix, read_payload_contacts, read_exact_collision_contacts


@dataclass(frozen=True)
class ObservedToolContact:
    tool_collision: str
    other_collision: str
    point_container: tuple
    normal_toward_tool_container: tuple
    depth_m: float


@dataclass(frozen=True)
class ReleaseObservation:
    stamp_s: float
    joint_displacements_xz_m: tuple
    container_T_box: tuple
    container_T_tool: tuple
    lower: tuple
    contacts: tuple
    attached: bool
    constraint_present: bool
    attachment_create_count: int
    attachment_detach_count: int
    processed_commands: int
    tool_T_box_at_attach: tuple
    tool_contacts: tuple = ()
    tool_contact_components_complete: bool = False


def checked_pose(row):
    try:
        quaternion = np.array([row['orientation'][k] for k in ('x', 'y', 'z', 'w')])
        position = np.array([row['position'][k] for k in ('x', 'y', 'z')])
    except (KeyError, TypeError) as exc:
        raise ValueError('RELEASE_POSE_INCOMPLETE') from exc
    if not np.isfinite(np.r_[quaternion, position]).all() or abs(np.linalg.norm(quaternion) - 1.) > 1e-8:
        raise ValueError('RELEASE_POSE_INVALID')
    return pose_matrix(row)


class ReleaseObservationReader:
    def __init__(self, world_T_container, lower_dimensions, payload_id, *, tool_collision_names=()):
        frame = np.asarray(world_T_container, dtype=float).reshape(4, 4).copy()
        if (not np.isfinite(frame).all() or not np.allclose(frame[3], [0, 0, 0, 1]) or
                not np.allclose(frame[:3, :3].T @ frame[:3, :3], np.eye(3)) or
                not np.isclose(np.linalg.det(frame[:3, :3]), 1.)):
            raise ValueError('RELEASE_FRAME_INVALID')
        self._container_T_world = np.linalg.inv(frame)
        self._lower = {name: tuple(size) for name, size in lower_dimensions.items()}
        if not self._lower or any(len(size) != 3 or not np.isfinite(size).all() or
                min(size) <= 0 for size in self._lower.values()):
            raise ValueError('RELEASE_LOWER_DIMENSIONS_INVALID')
        self._payload_id = payload_id
        self._tool_collisions = tuple(tool_collision_names)
        if len(set(self._tool_collisions)) != len(self._tool_collisions):
            raise ValueError('RELEASE_TOOL_COLLISION_NAMES_INVALID')

    def read(self, native):
        flags = ('ready', 'attached', 'joint_positions_complete', 'contacts_component_available',
                 'attachment_joint_component_present', 'payload_pose_command_component_present')
        if any(type(native.get(name)) is not bool for name in flags):
            raise ValueError('RELEASE_NATIVE_FLAGS_INVALID')
        if not native['ready'] or not native['joint_positions_complete'] or not native['contacts_component_available']:
            raise ValueError('RELEASE_NATIVE_INCOMPLETE')
        if native['joint_names'] != ['release_x', 'release_z']:
            raise ValueError('RELEASE_JOINT_NAMES_INVALID')
        q = tuple(native['q']); stamp = native['sim_time_s']
        if (len(q) != 2 or any(isinstance(v, bool) for v in q) or isinstance(stamp, bool) or
                not np.isfinite(q).all() or not np.isfinite(stamp) or stamp < 0):
            raise ValueError('RELEASE_NATIVE_JOINTS_OR_STAMP_INVALID')
        for name in ('pose_command_count', 'attachment_create_count', 'attachment_detach_count', 'processed_commands'):
            value = native.get(name)
            if type(value) is not int or value < 0:
                raise ValueError('RELEASE_NATIVE_COUNT_INVALID:' + name)
        if native['pose_command_count'] or native['payload_pose_command_component_present']:
            raise ValueError('RELEASE_PAYLOAD_COMMAND_FORBIDDEN')
        poses = native['observed_model_poses_world']
        if set(poses) != set(self._lower):
            raise ValueError('RELEASE_LOWER_SET_CHANGED')
        lower = []
        for name, size in self._lower.items():
            if poses[name].get('valid') is not True:
                raise ValueError('RELEASE_LOWER_POSE_INVALID:' + name)
            frame = self._container_T_world @ checked_pose(poses[name]['pose'])
            lower.append(ObservedBody(name, size, tuple(frame.ravel()), stamp))
        box = self._container_T_world @ checked_pose(native['payload_pose_world'])
        tool = self._container_T_world @ checked_pose(native['link_pose_world'])
        relation = np.eye(4)
        xyz = np.asarray(native['link_T_payload_xyz']); quat = np.asarray(native['link_T_payload_quat_xyzw'])
        if xyz.shape != (3,) or quat.shape != (4,) or not np.isfinite(np.r_[xyz, quat]).all() or abs(np.linalg.norm(quat) - 1.) > 1e-8:
            raise ValueError('RELEASE_ATTACHMENT_RELATION_INVALID')
        relation[:3, 3] = xyz; relation[:3, :3] = Rotation.from_quat(quat).as_matrix()
        contacts = read_payload_contacts(native['payload_contacts'], self._payload_id, self._container_T_world)
        tool_contacts = []
        if self._tool_collisions:
            components = native.get('parent_collision_contacts')
            if not isinstance(components, dict) or set(components) != set(self._tool_collisions):
                raise ValueError('RELEASE_TOOL_CONTACT_SET_INCOMPLETE')
            for name in self._tool_collisions:
                component = components[name]
                if component.get('available') is not True or 'contacts' not in component:
                    raise ValueError('RELEASE_TOOL_CONTACT_COMPONENT_UNAVAILABLE:' + name)
                identity = 'release_carriage::tool::' + name
                for contact in read_exact_collision_contacts(component['contacts'], identity, self._container_T_world):
                    tool_contacts.append(ObservedToolContact(identity, contact.other_collision,
                        contact.point_container, contact.normal_toward_observed_container, contact.depth_m))
        return ReleaseObservation(float(stamp), q, tuple(box.ravel()), tuple(tool.ravel()),
            tuple(lower), contacts, native['attached'], native['attachment_joint_component_present'],
            native['attachment_create_count'], native['attachment_detach_count'],
            native['processed_commands'], tuple(relation.ravel()), tuple(tool_contacts), bool(self._tool_collisions))


class ReleaseObservationBuffer:
    """Check ordering and freshness for timestamped native and clock records."""

    def __init__(self, output, policy, physics_step_s):
        self.output = Path(output)
        self.policy = policy
        self._lock = threading.Lock()
        self._queue = deque()
        self._armed = False
        self._limit = math.ceil(policy.observation_max_age_s / physics_step_s) * 2
        self.latest = self.clock = self.clock_wall = self.native_wall = None
        self.max_backlog_s = 0.
        self.last_delivered = None
        self.freshness_failure = None

    def _save(self, name, value):
        (self.output / name).write_text(json.dumps(value, indent=2, allow_nan=False) + '\n')

    def accept_native(self, row):
        try:
            native = json.loads(row['data']); stamp = native['sim_time_s']
            with self._lock:
                if self.latest is not None and stamp <= self.latest['sim_time_s']:
                    raise ValueError('RELEASE_NATIVE_TIME_NOT_INCREASING')
                self.latest = native; self.native_wall = time.monotonic()
                if self._armed:
                    if len(self._queue) >= self._limit:
                        raise RuntimeError('RELEASE_NATIVE_QUEUE_OVERFLOW')
                    self._queue.append(native)
        except Exception:
            self._save('bad_native.json', row)
            raise
        return stamp

    def accept_clock(self, row):
        sim = row['sim']; stamp = float(sim.get('sec', 0)) + float(sim.get('nsec', 0))*1e-9
        with self._lock:
            self.clock = stamp; self.clock_wall = time.monotonic()
        return stamp

    def arm(self):
        with self._lock:
            if self.latest is None:
                raise ValueError('RELEASE_NATIVE_NOT_READY')
            self._queue.clear(); self._queue.append(self.latest); self._armed = True
            self.last_delivered = None

    def current_native(self):
        """Return an owned snapshot; callers cannot mutate transport state."""
        with self._lock:
            return deepcopy(self.latest)

    @property
    def discovered(self):
        with self._lock:
            return self.latest is not None and self.clock is not None

    def next_native(self, *, check_fresh=True):
        with self._lock:
            # observation_max_age_s is in simulation stamp time. A physics
            # pause advances neither cargo nor that clock; use the separate
            # condition-wait WALL budget to detect a stalled transport/server.
            wall_now = time.monotonic()
            if check_fresh and self._armed and (
                    self.clock_wall is None or self.native_wall is None
                    or wall_now-self.clock_wall > self.policy.condition_wait_budget_s
                    or wall_now-self.native_wall > self.policy.condition_wait_budget_s):
                self.freshness_failure = dict(reason='RELEASE_STREAM_WALL_TIMEOUT',
                    clock_silence_wall_s=None if self.clock_wall is None else wall_now-self.clock_wall,
                    native_silence_wall_s=None if self.native_wall is None else wall_now-self.native_wall,
                    condition_wait_budget_wall_s=self.policy.condition_wait_budget_s,
                    queue_count=len(self._queue), clock_stamp_s=self.clock,
                    latest_native_stamp_s=self.latest['sim_time_s'] if self.latest else None)
                self._save('freshness_failure.json', self.freshness_failure)
                raise RuntimeError('RELEASE_STREAM_WALL_TIMEOUT')
            row = self._queue.popleft() if self._armed and self._queue else None
            if not self._armed and self.latest and self.latest['sim_time_s'] != self.last_delivered:
                row = self.latest
            if row is None:
                return None
            if check_fresh:
                if self.clock is None or self.clock_wall is None:
                    raise RuntimeError('RELEASE_CLOCK_MISSING')
                lag = max(self.clock, self.latest['sim_time_s'])-row['sim_time_s']
                self.max_backlog_s = max(self.max_backlog_s, lag)
                if lag > self.policy.observation_max_age_s:
                    self.freshness_failure = dict(reason='RELEASE_OBSERVATION_STALE',
                        processing_backlog_sim_s=lag, observation_max_age_sim_s=self.policy.observation_max_age_s,
                        clock_stamp_s=self.clock, native_stamp_s=row['sim_time_s'],
                        latest_native_stamp_s=self.latest['sim_time_s'], queue_count=len(self._queue))
                    self._save('freshness_failure.json', self.freshness_failure)
                    raise RuntimeError('RELEASE_OBSERVATION_STALE')
            self.last_delivered = row['sim_time_s']
            return row
