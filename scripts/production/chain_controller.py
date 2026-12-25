"""Reconcile each executed trajectory with its admission, result and physical endpoints."""
from collections import deque
from dataclasses import dataclass
from hashlib import sha256
import json
import math
import re

import numpy as np
from action_msgs.msg import GoalStatus
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import MoveItErrorCodes, PlanningScene
from trajectory_msgs.msg import JointTrajectory

from accept_simulation import require
from chain_records import decode_cdr, read_payload
from chain_scene import bounded_recording
from chain_suffix import SuffixReplay
from luggage_msgs.srv import ValidateRouteV2
from luggage_planning.joint_operation.certification import _valid_response, _wire_leg, _wire_sample_count
from luggage_planning.joint_operation.contracts import JointKnot, OperationLeg, OPERATION_JOINTS
from luggage_planning.joint_operation.motion import ENDPOINT_JOINT_TOLERANCE_RAD
from luggage_planning.joint_operation.trajectory_quality import (
    EXPLORE_QUALITY_LIMITS, validate_and_measure_trajectory_quality)
from luggage_planning.motion.certification_sampling import MAX_CERT_SAMPLE_DT_NS
from luggage_planning.motion.spline_timing_bounds import derivative_bounds


def _check_terminal(raw):
    reply = decode_cdr(raw, ExecuteTrajectory.Impl.GetResultService.Response)
    require(reply.status == GoalStatus.STATUS_SUCCEEDED
            and reply.result.error_code.val == MoveItErrorCodes.SUCCESS, 'CONTROLLER_TERMINAL')


def check_observation_dispatches(driver, facts, pose):
    rows = facts['records']
    dispatches, returns = [], []
    pending = None
    for row in rows:
        name = row['file'].partition('_')[2]
        if pending is not None:
            dispatched, goal = pending
            sent = goal['wall_monotonic']
            require(name == dispatched + '_result.cdr' and sent <= row['wall_monotonic'],
                    'OBSERVATION_TERMINAL')
            _check_terminal(read_payload(driver, row))
            if dispatched == f'observe_{pose}_dispatch':
                returns.append((sent, row['wall_monotonic']))
            dispatches.append((round(sent * 1e9), round(row['wall_monotonic'] * 1e9), driver, goal))
            pending = None
        elif name.endswith('_dispatch_goal.cdr'):
            require(name.startswith('observe_'), 'OBSERVATION_DISPATCH')
            pending = name.removesuffix('_goal.cdr'), row
        else:
            require(not name.endswith('_dispatch_result.cdr'), 'OBSERVATION_ORPHAN_RESULT')
    require(pending is None, 'OBSERVATION_TERMINAL')
    for cycle in facts['cycles'][:-1]:
        stage = cycle.get('prefix', '') + 'return_pick_ready'
        item, = [r for r in facts['stages'] if r['stage'] == stage]
        begin = item['begin']
        end = begin + item['elapsed_s']
        require(item['outcome'] == 'pass' and cycle['begin'] <= begin <= end <= cycle['end']
                and sum(begin <= sent <= result <= end for sent, result in returns) == 1,
                'CONTROLLER_RETURN')
    return dispatches


def _target_samples(trajectory, count):
    from luggage_newton.uld_guard import _controller_curves

    curves = _controller_curves(trajectory)
    times = np.array([p.time_from_start.sec * 10**9 + p.time_from_start.nanosec for p in trajectory.points])
    period = 10_000_000
    require(times[-1] <= count * period, 'CONTROLLER_SHORT_TRACE')
    ticks = np.arange(0, times[-1], period)
    spans = np.searchsorted(times, ticks, side='right') - 1
    fraction = ((ticks - times[spans]) / np.diff(times)[spans])[:, None]
    powers = np.arange(6)
    weights = [1, 5, 10, 10, 5, 1] * (1 - fraction)**(5 - powers) * fraction**powers
    return np.einsum('ij,ijk->ik', weights, curves[spans])


class CommandTimeline:
    """Match each 100 Hz setpoint to a timed spline or a stationary hold."""
    def __init__(self, dispatches, initial):
        self.queue = deque(sorted(dispatches, key=lambda item: item[0]))
        end = 0
        for sent, finished, _, _ in self.queue:
            require(end < sent < finished, 'CONTROLLER_OVERLAP')
            end = finished
        self.window = []
        self.hold = list(initial)
        self.feedback = None
        self.starting = True
        self.prior_ns = 0

    def _complete(self):
        _, _, folder, record = self.queue.popleft()
        path = decode_cdr(read_payload(folder, record), ExecuteTrajectory.Goal).trajectory.joint_trajectory
        actual = np.asarray(self.window)
        expected = _target_samples(path, len(actual) - 1)
        end = list(path.points[-1].positions)
        for first in range(len(actual) - len(expected)):
            last = first + len(expected)
            if not np.all(actual[:first] == self.hold) or not np.all(actual[last:] == end):
                continue
            if np.max(np.abs(actual[first:last] - expected)) <= 1e-12:
                self.hold = end
                self.starting = False
                self.window.clear()
                return
        raise ValueError('CONTROLLER_SETPOINT:' + record['file'])

    def step(self, row):
        if row['seq'] == 1:
            self.feedback = row['q']
        target = row.get('target')
        if target is None:
            return
        now = row['received_ns']
        require(type(now) is int and now > self.prior_ns, 'CONTROLLER_STEP_TIME')
        self.prior_ns = now
        if self.queue and now >= self.queue[0][0]:
            self.window.append(target)
            if now >= self.queue[0][1]:
                self._complete()
            return
        if self.starting and target == self.feedback:
            self.hold = self.feedback
        require(target == self.hold, 'CONTROLLER_UNDISPATCHED')

    def finish(self):
        require(not self.queue, 'CONTROLLER_MISSING_TRAJECTORY')


def _expected_leg(plan, index, verdict, admission):
    require(verdict and verdict['accepted'] is True and verdict['reason'] == 'NATIVE_SUFFIX_CHECKED'
            and type(verdict['index']) is type(admission['index']) is int
            and verdict['index'] == admission['index'] == index
            and admission['plan_digest'] == plan.plan_digest
            and admission['certificate_id'] == plan.certificate_id
            and all(admission[k] == verdict[k] and re.fullmatch('[0-9a-f]{64}', admission[k])
                    for k in ('native_validation_id', 'scene_sha256')), 'CONTROLLER_ADMISSION')
    return plan.legs[index].trajectory.trajectory


def _view_trajectory(request, stamp):
    leg, = request.legs
    path = leg.knots
    require(2 <= len(path.points) <= leg.n_samples <= 50000
            and len(leg.sample_times_ns) == leg.n_samples
            and len(leg.sample_positions_flat) == 6 * leg.n_samples
            and validate_and_measure_trajectory_quality(
                path, canonical_joints=OPERATION_JOINTS, limits=EXPLORE_QUALITY_LIMITS).accepted,
            'CONTROLLER_VIEW_TRAJECTORY')
    knots = tuple(JointKnot(p.positions, p.velocities, p.accelerations, (),
                            p.time_from_start.sec * 10**9 + p.time_from_start.nanosec) for p in path.points)
    view = OperationLeg('post_place_explore', 'retreat', request.request_id, request.scene_revision,
                        stamp, OPERATION_JOINTS, knots)
    if stamp is not None:
        route = json.dumps(view.trajectory_record(), sort_keys=True).encode()
        require(request.route_digest == sha256(route).hexdigest(), 'CONTROLLER_VIEW_ROUTE')
    require(_wire_sample_count(view) == leg.n_samples, 'CONTROLLER_VIEW_SAMPLE_COUNT')
    expected = _wire_leg(view)
    expected.load_state_index = 0
    require(leg == expected, 'CONTROLLER_VIEW_SAMPLES')
    velocity, acceleration = derivative_bounds(
        [k.positions for k in knots], [k.time_from_start_ns / 1e9 for k in knots],
        [k.velocities for k in knots], [k.accelerations for k in knots])
    require(velocity <= min(request.joint_velocity_limits) * (1 + 1e-9)
            and acceleration <= min(request.joint_acceleration_limits) * (1 + 1e-9),
            'CONTROLLER_VIEW_LIMITS')
    return expected.knots


def _expected_view(plan, certified, admission, *, bounded=False):
    require(all(isinstance(admission.get(k), str) and re.fullmatch('[0-9a-f]{64}', admission[k])
                for k in ('route_digest', 'scene_digest', 'native_validation_id')),
            'CONTROLLER_VIEW_ADMISSION')
    key = admission['route_digest'], admission['scene_digest']
    require(key in certified, 'CONTROLLER_VIEW_CERTIFICATE')
    request, response = certified.pop(key)
    prefix = plan.request_id + ':explore:'
    require(key == (request.route_digest, request.scene_digest)
            and request.request_id.startswith(prefix) and request.request_id[len(prefix):].strip()
            and request.scene_revision == plan.scene_revision
            and request.max_sample_dt_ns == MAX_CERT_SAMPLE_DT_NS and request.max_sample_step_m == .01
            and request.distance_stride == 2**30 and 0 < request.budget_s <= 30.
            and len(request.legs) == len(request.load_state_scenes) == 1
            and not request.load_state_scenes[0].is_diff
            and not request.load_state_scenes[0].robot_state.is_diff
            and not request.load_state_scenes[0].robot_state.attached_collision_objects,
            'CONTROLLER_VIEW_REQUEST')
    require(not _valid_response(response, request, plan.model_sha256), 'CONTROLLER_VIEW_CERTIFICATE')
    result, = response.leg_results
    require(not response.detail and not result.detail and result.distance_queries == 1
            and all(math.isnan(d) for d in result.min_distance_m[1:])
            and all(t > 0 and t.is_integer() for t in (result.distance_time_ns, result.collision_time_ns,
                                                       result.leg_time_ns, response.service_time_ns))
            and result.distance_time_ns + result.collision_time_ns <= result.leg_time_ns <= response.service_time_ns,
            'CONTROLLER_VIEW_RESPONSE')
    stamp = None
    if not bounded:
        from luggage_planning.joint_operation.motion import view_response_digest

        stamp = admission.get('robot_state_stamp_ns')
        require(type(stamp) is int and 0 <= stamp < 2**64, 'CONTROLLER_VIEW_ROUTE')
        require(admission['native_validation_id'] == view_response_digest(response),
                'CONTROLLER_VIEW_RESPONSE_DIGEST')
    return _view_trajectory(request, stamp)


@dataclass(frozen=True)
class _Event:
    name: str
    record: dict
    raw: bytes

    @property
    def time(self):
        return self.record['monotonic_ns']

    @staticmethod
    def end_after(row, previous):
        start = row.get('monotonic_ns')
        end = row.get('written_monotonic_ns', start)
        require(type(start) is type(end) is int and previous < start <= end, 'CONTROLLER_SUFFIX_ORDER')
        return end


class _ViewOptimization:
    def __init__(self, incumbent, started):
        self.incumbent = incumbent
        self.started = started
        self.worker = {}
        self.checks = []
        self.proposal = None
        self.reply = None
        self.validated = None

    def record(self, row, name, end):
        require(name not in self.worker, 'CONTROLLER_VIEW_OPTIMIZER')
        self.worker[name] = row, end

    def output(self, folder):
        def message(name, schema):
            require(name in self.worker, 'CONTROLLER_VIEW_OPTIMIZER_INPUT')
            return decode_cdr(read_payload(folder, self.worker[name][0]), schema)

        request, _ = self.incumbent
        require(message('input_seed.cdr', JointTrajectory) == request.legs[0].knots
                and message('input_scene.cdr', PlanningScene) == request.load_state_scenes[0],
                'CONTROLLER_VIEW_OPTIMIZER_INPUT')
        return message('output.cdr', JointTrajectory)

    def propose(self, folder, request):
        original, _ = self.incumbent
        require(self.proposal is None and request.request_id == original.request_id
                and len(request.legs) == len(original.legs) == 1
                and len(request.load_state_scenes) == len(original.load_state_scenes) == 1
                and request.route_digest != original.route_digest
                and request.load_state_scenes == original.load_state_scenes
                and request.legs[0].knots == self.output(folder), 'CONTROLLER_VIEW_OPTIMIZER_PATH')
        require(len(self.checks) == 1 and self.checks[0] > self.worker['output.cdr'][1],
                'CONTROLLER_VIEW_OPTIMIZER_ORDER')
        self.proposal = request

    def select(self, result, model):
        original, response = self.incumbent
        require(not _valid_response(response, original, model), 'CONTROLLER_VIEW_OPTIMIZER_SEED')
        if not result['adopted']:
            return original
        elapsed = result.get('elapsed_s')
        require(self.reply is not None and not _valid_response(self.reply, self.proposal, model)
                and len(self.checks) == 2 and self.checks[-1] > self.validated
                and self.proposal.legs[0].knots.points and original.legs[0].knots.points,
                'CONTROLLER_VIEW_OPTIMIZER_CERTIFICATE')
        require(type(elapsed) in (float, int) and 0 < elapsed < math.inf
                and self.worker['output.cdr'][1] - self.started < 10**9
                and self.checks[-1] - self.started < 2 * 10**9
                and self.checks[-1] - self.started <= elapsed * 10**9, 'CONTROLLER_VIEW_OPTIMIZER_TIME')

        def duration(request):
            stamp = request.legs[0].knots.points[-1].time_from_start
            return (stamp.sec * 10**9 + stamp.nanosec) / 10**9

        require(duration(self.proposal) + elapsed < duration(original), 'CONTROLLER_VIEW_OPTIMIZER_GAIN')
        return self.proposal


class _ViewTrial:
    def __init__(self, attempt=0, retry_route=None):
        self.attempt = attempt
        self.retry_route = retry_route
        self.state = 'unchecked'
        self.requests = {}
        self.certified = {}
        self.clearances = {}
        self.incumbent = self.optimizer = self.selected = None

    def ready(self):
        require(self.state == 'unchecked', 'CONTROLLER_VIEW_REFRESH')

    def begin_refresh(self):
        require(self.state == 'retry', 'CONTROLLER_VIEW_REFRESH')
        self.state = 'capturing'

    def refreshed(self, limit, model):
        require(self.state == 'capturing' and self.attempt + 1 < limit, 'CONTROLLER_VIEW_REFRESH')
        require(self.incumbent is not None and not _valid_response(
            self.incumbent[1], self.incumbent[0], model), 'CONTROLLER_VIEW_CERTIFICATE')
        chosen = self.selected if self.selected is not None else self.incumbent[0]
        return _ViewTrial(self.attempt + 1, self.route(chosen))

    @staticmethod
    def route(request):
        return request.request_id, request.scene_revision, request.route_digest, request.legs

    def source(self, verdict, revision, pending, end):
        checked = verdict.get('checked_revision')
        current = verdict.get('current_revision')
        require(verdict.get('policy') == 'lifecycle_and_world' and verdict.get('source_admitted') is True
                and type(verdict.get('world_equal')) is bool and type(checked) is type(current) is int
                and 0 <= checked <= current and (revision is None or checked == revision),
                'CONTROLLER_VIEW_SOURCE')
        require(self.state not in ('retry', 'capturing'), 'CONTROLLER_VIEW_SOURCE_ORDER')
        if pending:
            require(self.state == 'unchecked' and tuple(e.name for e in pending) ==
                    ('observation_motion_goal', 'observation_motion_admission.json'), 'CONTROLLER_VIEW_SOURCE_ORDER')
        if not verdict['world_equal']:
            self.state = 'changed'
        else:
            require(self.state != 'changed', 'CONTROLLER_VIEW_SOURCE')
            if self.optimizer is not None:
                self.optimizer.checks.append(end)
            self.state = 'current' if self.state == 'unchecked' else 'optimizing'

    def optimizing(self):
        require(self.state in ('unchecked', 'current', 'optimizing'), 'CONTROLLER_VIEW_REFRESH')
        self.state = 'optimizing'

    def artifact(self, row, name, end):
        if self.optimizer is None:
            require(self.incumbent and self.state == 'current' and self.selected is None,
                    'CONTROLLER_VIEW_OPTIMIZER_ORDER')
            self.optimizer = _ViewOptimization(self.incumbent, row['monotonic_ns'])
        self.optimizing()
        self.optimizer.record(row, name.removeprefix('explore_postprocess_'), end)

    def postprocess(self, result, model):
        reason = result.get('reason')
        require(self.state not in ('retry', 'capturing') and isinstance(reason, str) and reason
                and self.selected is None
                and result.get('adopted') is (reason == 'CERTIFIED_NET_IMPROVEMENT'), 'CONTROLLER_VIEW_OPTIMIZER')
        if reason == 'INPUT_INVALID_OR_STOPPED':
            require(self.state == 'changed', 'CONTROLLER_VIEW_SOURCE')
            self.state = 'retry'
        else:
            require(self.state != 'changed' and self.incumbent, 'CONTROLLER_VIEW_SOURCE')
            if self.optimizer is None:
                require(not result['adopted'], 'CONTROLLER_VIEW_OPTIMIZER_INPUT')
                self.selected = self.incumbent[0]
            else:
                self.selected = self.optimizer.select(result, model)
                self.optimizer = None
            self.state = 'unchecked'

    def authorize(self):
        require(self.state == 'current', 'CONTROLLER_VIEW_SOURCE')
        self.state = 'unchecked'

    def outcome(self, success):
        require(self.state == ('unchecked' if success else 'changed'), 'CONTROLLER_VIEW_SOURCE')
        if not success:
            self.state = 'retry'

    def request(self, folder, row, suffix):
        if self.state != 'unchecked':
            self.optimizing()
        request = decode_cdr(read_payload(folder, row), ValidateRouteV2.Request)
        expires = suffix.check_view(row, request)
        if self.retry_route is not None:
            require(self.route(request) == self.retry_route, 'CONTROLLER_VIEW_SELECTION')
            self.selected = request
            self.retry_route = None
        elif self.optimizer is not None:
            self.optimizer.propose(folder, request)
        elif self.selected is not None:
            quality = validate_and_measure_trajectory_quality(
                self.selected.legs[0].knots, canonical_joints=OPERATION_JOINTS, limits=EXPLORE_QUALITY_LIMITS)
            require(request.request_id == self.selected.request_id + ':corridor' and not quality.accepted
                    and quality.reason.startswith('EXPLORATION_EXCESSIVE_JOINT_'), 'CONTROLLER_VIEW_SELECTION')
            self.certified.clear()
            self.clearances.clear()
            self.incumbent = None
            self.selected = None
        self.requests[request.request_id] = request, expires

    def response(self, folder, row):
        if self.state != 'unchecked':
            self.optimizing()
        response = decode_cdr(read_payload(folder, row), ValidateRouteV2.Response)
        require(response.request_id in self.requests, 'CONTROLLER_VIEW_REQUEST')
        request, expires = self.requests.pop(response.request_id)
        key = response.route_digest, response.scene_digest
        if self.optimizer is None:
            self.incumbent = request, response
        else:
            require(request is self.optimizer.proposal and self.optimizer.reply is None,
                    'CONTROLLER_VIEW_OPTIMIZER_CERTIFICATE')
            self.optimizer.reply = response
            self.optimizer.validated = row.get('written_monotonic_ns', row['monotonic_ns'])
        self.certified[key] = request, response
        self.clearances.setdefault(key, []).append(expires)


class _StrictSources:
    def __init__(self):
        self.revision = None
        self.checked_ns = 0
        self.barrier_attempt = 0
        self.events = []

    def capture(self, timing):
        revision = timing.get('map_revision')
        require(type(revision) is int and revision >= 0, 'CONTROLLER_SUFFIX_SOURCE')
        if self.revision is not None:
            self.events.append('capture')
        self.revision = revision

    def source(self, verdict, end, native, pending):
        checked = verdict.get('checked_revision')
        current = verdict.get('current_revision')
        require(verdict.get('policy') == 'lifecycle_and_world' and verdict.get('source_admitted') is True
                and type(verdict.get('world_equal')) is bool and type(checked) is type(current) is int
                and self.revision == checked <= current, 'CONTROLLER_SUFFIX_SOURCE')
        expected = () if native is None else ('motion_goal', 'motion_admission')
        require(tuple(e.name for e in pending) == expected, 'CONTROLLER_SUFFIX_ORDER')
        self.checked_ns = end
        self.events.append(verdict['world_equal'])

    def decision(self, request_ns):
        require(request_ns is None or request_ns > self.checked_ns, 'CONTROLLER_SUFFIX_ORDER')
        self.events.append('native')

    def validate(self, native, attempt):
        accepted = native['accepted']
        require(type(accepted) is bool and type(native['index']) is type(native.get('map_revision')) is int
                and native['map_revision'] == self.revision, 'CONTROLLER_SUFFIX_SOURCE')
        expected = [] if self.barrier_attempt is not None else (['capture', True] if attempt else [True])
        expected.append('capture')
        if accepted:
            expected.extend([True, 'native', True])
        else:
            require(native.get('native_validation_id') == '', 'CONTROLLER_SUFFIX_SOURCE')
            if native['reason'] == 'CERTIFICATE_OR_SOURCE_NOT_CURRENT':
                expected.append(False)
            else:
                require(native['reason'] == 'CERTIFICATE_OR_SOURCE_CHANGED_DURING_REVALIDATION',
                        'CONTROLLER_SUFFIX_SOURCE')
                expected.extend([True, 'native', False])
        require(self.events == expected, 'CONTROLLER_SUFFIX_ORDER')
        self.events.clear()

    def barrier(self, receipt, native, limit):
        require(native and not self.events and type(receipt.get('index')) is int
                and receipt['index'] == native['index'] and receipt['accepted'] is native['accepted']
                and receipt['reason'] == native['reason']
                and receipt.get('retryable_source_change') is (not native['accepted'])
                and type(receipt.get('attempt')) is int and receipt['attempt'] == self.barrier_attempt < limit,
                'CONTROLLER_SUFFIX_BARRIER')
        self.barrier_attempt = None if native['accepted'] else self.barrier_attempt + 1

    def outcome(self, outcome, native):
        require(self.barrier_attempt is None, 'CONTROLLER_SUFFIX_BARRIER')
        if outcome['reason'] == 'CURRENT_SOURCE_REFUSED':
            require(native is None and self.events == (['capture', False] if outcome['attempt'] else [False]),
                    'CONTROLLER_SUFFIX_ORDER')
        elif outcome['reason'] == 'BOUND_NATIVE_ADMISSION_REQUIRED':
            require(native and not native['accepted'] and not self.events, 'CONTROLLER_SUFFIX_ORDER')
        else:
            require(native and native['accepted'] and self.events == [outcome['success']], 'CONTROLLER_SUFFIX_SOURCE')
        self.events.clear()
        if outcome['success'] and outcome['index'] in (1, 4):
            self.barrier_attempt = 0


class ControllerReplay:
    def __init__(self, profile):
        self.profile = profile
        self.attempts = int(profile.get('operation_source_refresh_attempts', 2))
        require(1 <= self.attempts <= 8, 'CONTROLLER_ATTEMPTS')
        self.start = float(profile.get('start_tolerance_rad', .01))
        self.end = float(profile.get('operation_endpoint_joint_tolerance_rad', ENDPOINT_JOINT_TOLERANCE_RAD))
        self.age_ns = int(profile.get('operation_joint_max_age_ns', 1_000_000_000))
        self.uuids = set()
        self.samples = {}
        self.dispatches = []
        self.last_clock = 0

    def _measure(self, raw, knot, tolerance):
        sample = json.loads(raw)
        stamp, clock, q = sample['stamp_ns'], sample['clock_ns'], sample['q']
        require(type(stamp) is type(clock) is int and 0 < stamp <= clock
                and clock - stamp <= self.age_ns and clock >= self.last_clock
                and sample['tolerance_rad'] == tolerance and sample['expected'] == list(knot.positions)
                and len(q) == len(knot.positions) == 6
                and all(type(a) in (float, int) and abs(a-b) <= tolerance for a, b in zip(q, knot.positions))
                and self.samples.setdefault(stamp, q) == q, 'CONTROLLER_JOINTS')
        self.last_clock = clock
        return stamp

    def _submitted(self, folder, trajectory, events, expires):
        goal, _, first, dispatch, acceptance, terminal, last = events
        self._measure(first.raw, trajectory.points[0], self.start)
        sent = json.loads(dispatch.raw)
        end = trajectory.points[-1].time_from_start
        duration = end.sec * 10**9 + end.nanosec
        deadline = sent['deadline_monotonic_s']
        require(type(sent['monotonic_ns']) is int
                and first.record.get('written_monotonic_ns', first.time) < sent['monotonic_ns'] <= dispatch.time
                and math.isfinite(deadline) and terminal.time <= deadline * 1e9
                and sent['joint_names'] == trajectory.joint_names
                and sent['planned_duration_ns'] == duration > 0, 'CONTROLLER_DISPATCH')
        ack = json.loads(acceptance.raw)
        begin = sent['monotonic_ns']
        if goal.name == 'observation_motion_goal':
            if 'send_begin_monotonic_ns' in ack or 'send_return_monotonic_ns' in ack:
                written = dispatch.record.get('written_monotonic_ns')
                begin = ack.get('send_begin_monotonic_ns')
                returned = ack.get('send_return_monotonic_ns')
                require(type(written) is type(begin) is type(returned) is int
                        and written < begin <= returned <= acceptance.time, 'CONTROLLER_VIEW_SEND_ORDER')
            else:
                begin = dispatch.record.get('written_monotonic_ns', dispatch.time)
                returned = acceptance.time
            require(type(expires) in (float, int) and returned / 10**9 < expires < math.inf,
                    'CONTROLLER_VIEW_ULD_EXPIRED')
        uuid = tuple(ack['goal_uuid'])
        require(ack['accepted'] is True and len(uuid) == 16 and any(uuid) and uuid not in self.uuids
                and all(type(b) is int and 0 <= b <= 255 for b in uuid), 'CONTROLLER_ACCEPTANCE')
        self.uuids.add(uuid)
        _check_terminal(terminal.raw)
        before = self.last_clock
        stamp = self._measure(last.raw, trajectory.points[-1], self.end)
        require(stamp >= before + duration, 'CONTROLLER_ENDPOINT_TIME')
        self.dispatches.append((begin, terminal.time, folder, goal.record))

    def _attempt(self, folder, plan, index, trial, verdict, records, outcome):
        view = trial is not None
        pair = (('observation_motion_goal', 'observation_motion_admission.json') if view
                else ('motion_goal', 'motion_admission'))
        names = tuple(event.name for event in records)
        success = outcome['success']
        require(type(success) is bool and outcome['terminal'] is True and outcome['submitted'] is success,
                'CONTROLLER_OUTCOME')
        if success:
            require(outcome['reason'] == 'CONTROLLER_SUCCEEDED' and names == pair + (
                'motion_measured_joints', 'motion_dispatch.json', 'motion_acceptance', 'motion_terminal',
                'motion_measured_joints'), 'CONTROLLER_SEQUENCE')
        else:
            if view:
                require(trial.certified and outcome['reason'] in ('CURRENT_SOURCE_REFUSED', 'CURRENT_SOURCE_CHANGED'),
                        'CONTROLLER_RETRY')
            require(outcome['reason'] in ('CURRENT_SOURCE_REFUSED', 'CURRENT_SOURCE_CHANGED',
                                          'BOUND_NATIVE_ADMISSION_REQUIRED')
                    and (names == pair if outcome['reason'] == 'CURRENT_SOURCE_CHANGED' else not names),
                    'CONTROLLER_RETRY')
            if not records:
                return
        admission = json.loads(records[1].raw)
        if view and trial.selected is not None:
            require((admission.get('route_digest'), admission.get('scene_digest')) ==
                    (trial.selected.route_digest, trial.selected.scene_digest), 'CONTROLLER_VIEW_SELECTION')
        trajectory = (_expected_view(plan, trial.certified, admission, bounded=bounded_recording(folder)) if view
                      else _expected_leg(plan, index, verdict, admission))
        expected = ExecuteTrajectory.Goal()
        expected.trajectory.joint_trajectory = trajectory
        require(tuple(trajectory.joint_names) == OPERATION_JOINTS and len(trajectory.points) >= 2
                and decode_cdr(records[0].raw, ExecuteTrajectory.Goal) == expected, 'CONTROLLER_TRAJECTORY')
        if success:
            expires = None
            if view:
                proofs = trial.clearances[admission['route_digest'], admission['scene_digest']]
                require(len(proofs) == 1, 'CONTROLLER_VIEW_AMBIGUOUS')
                expires, = proofs
            self._submitted(folder, trajectory, records, expires)

    def verify(self, folder, plan, records):
        require(len(plan.legs) == 6, 'CONTROLLER_LEGS')
        require({r['file'] for r in records} == {p.name for p in folder.glob('*.gz')},
                'CONTROLLER_INVENTORY')
        suffix = SuffixReplay(folder, plan, self.profile, records)
        suffix.scenes.validate_sources()
        strict = _StrictSources()
        index = attempt = 0
        request_ns = None
        motion_ns = rpc_ns = 0
        native = None
        trial = None
        revision = None
        tried = set()
        pending = []
        for number, row in enumerate(records):
            filename = row['file']
            require(filename.startswith(f'{number:05d}_'), 'CONTROLLER_INDEX')
            name = filename[6:].removesuffix('.gz')
            if name in ('request', 'response'):
                require(index < 6 and suffix.witness is None, 'CONTROLLER_SUFFIX_ORDER')
                if pending:
                    require(suffix.pipeline.prefetch and any(e.name == 'motion_acceptance' for e in pending),
                            'CONTROLLER_SUFFIX_ORDER')
                else:
                    require(native is None, 'CONTROLLER_SUFFIX_ORDER')
                rpc_ns = _Event.end_after(row, rpc_ns if suffix.pipeline.prefetch else max(rpc_ns, motion_ns))
                if name == 'request':
                    request_ns = row['monotonic_ns']
                    suffix.request(row)
                else:
                    suffix.response(folder, row)
                    if not suffix.pipeline.reuse:
                        strict.decision(request_ns)
                        motion_ns = rpc_ns
                continue
            if index < 6 and name in ('execution_capture_timing.json', 'current_source_verdict.json'):
                motion_ns = _Event.end_after(row, motion_ns)
                data = json.loads(read_payload(folder, row))
                if name == 'execution_capture_timing.json':
                    require(not pending and native is None, 'CONTROLLER_SUFFIX_ORDER')
                    strict.capture(data)
                else:
                    strict.source(data, motion_ns, native, pending)
                continue
            if index == 6 and name == 'execution_capture_timing.json':
                revision = json.loads(read_payload(folder, row))['map_revision']
                require(type(revision) is int, 'CONTROLLER_VIEW_SOURCE')
            if index == 6 and name == 'current_source_verdict.json':
                require(trial is not None, 'CONTROLLER_VIEW_SOURCE_ORDER')
                motion_ns = _Event.end_after(row, motion_ns)
                trial.source(json.loads(read_payload(folder, row)), revision, pending, motion_ns)
                continue
            if name == 'explore_postprocess.json' or name.startswith('explore_postprocess_'):
                require(trial is not None and not pending, 'CONTROLLER_VIEW_OPTIMIZER')
                motion_ns = _Event.end_after(row, motion_ns)
                if name == 'explore_postprocess.json':
                    trial.postprocess(json.loads(read_payload(folder, row)), plan.model_sha256)
                else:
                    trial.artifact(row, name, motion_ns)
                continue
            if name in ('explore_proposal.json', 'explore_refresh_scene.cdr') or (
                    trial is not None and name == 'execution_capture_timing.json'):
                require(index == 6 and not pending, 'CONTROLLER_SUFFIX_ORDER')
                motion_ns = _Event.end_after(row, max(motion_ns, rpc_ns))
                if name == 'explore_proposal.json':
                    if trial is not None:
                        trial.ready()
                    view_name = json.loads(read_payload(folder, row))['view']
                    require(isinstance(view_name, str) and view_name and view_name not in tried,
                            'CONTROLLER_VIEW_PROPOSAL')
                    tried.add(view_name)
                    trial = _ViewTrial()
                elif name == 'execution_capture_timing.json':
                    trial.begin_refresh()
                else:
                    require(trial is not None, 'CONTROLLER_VIEW_REFRESH')
                    trial = trial.refreshed(self.attempts, plan.model_sha256)
                continue
            if name in ('native_witness_reuse.json', 'native_suffix_verdict.json', 'barrier_validation_attempt.json',
                        'explore_native_request', 'explore_native_response'):
                require(not pending, 'CONTROLLER_SUFFIX_ORDER')
                motion_ns = max(motion_ns, rpc_ns)
            elif not (name.startswith(('motion_', 'observation_motion_'))
                      or name in ('strict_motion_outcome.json', 'explore_motion_outcome.json')):
                continue
            motion_ns = _Event.end_after(row, motion_ns)
            if name == 'native_witness_reuse.json':
                witness = json.loads(read_payload(folder, row))
                require(native is None and witness['original_validation_id'] in suffix.pairs, 'CONTROLLER_SUFFIX_REUSE')
                suffix.reuse(witness)
                strict.decision(request_ns if witness['reuse'] == 'call' else None)
            elif name == 'native_suffix_verdict.json':
                require(native is None, 'CONTROLLER_SUFFIX_ORDER')
                native = json.loads(read_payload(folder, row))
                require(native['index'] == index, 'CONTROLLER_SUFFIX_INDEX')
                suffix.check(folder, native, row['monotonic_ns'])
                strict.validate(native, attempt)
            elif name == 'barrier_validation_attempt.json':
                barrier = json.loads(read_payload(folder, row))
                strict.barrier(barrier, native, self.attempts)
                native = None
            elif name == 'explore_native_request':
                require(trial is not None, 'CONTROLLER_VIEW_REQUEST')
                trial.request(folder, row, suffix)
            elif name == 'explore_native_response':
                require(trial is not None, 'CONTROLLER_VIEW_REQUEST')
                trial.response(folder, row)
            elif name in ('strict_motion_outcome.json', 'explore_motion_outcome.json'):
                outcome = json.loads(read_payload(folder, row))
                view = name == 'explore_motion_outcome.json'
                require(type(outcome['attempt']) is int and 0 <= outcome['attempt'] < self.attempts
                        and (index == 6 and trial is not None and trial.attempt == outcome['attempt']
                             if view else index < 6 and type(outcome['index']) is int
                             and index == outcome['index'] and attempt == outcome['attempt']),
                        'CONTROLLER_ORDER')
                require(suffix.witness is None and (suffix.pipeline.prefetch or
                        suffix.pending is None and suffix.latest is None), 'CONTROLLER_SUFFIX_ORDER')
                if view:
                    trial.outcome(outcome['success'])
                else:
                    strict.outcome(outcome, native)
                self._attempt(folder, plan, index, trial, native, pending, outcome)
                native = None
                pending.clear()
                if view:
                    if outcome['success']:
                        trial = None
                elif outcome['success']:
                    index += 1
                    attempt = 0
                else:
                    attempt += 1
            else:
                if name == 'motion_goal':
                    require(native and native['accepted'] is True, 'CONTROLLER_SUFFIX_ORDER')
                elif trial is not None and (name == 'observation_motion_goal'
                                             or name == 'motion_measured_joints' and len(pending) == 2):
                    trial.authorize()
                elif name == 'motion_acceptance':
                    rpc_ns = motion_ns
                pending.append(_Event(name, row, read_payload(folder, row)))
        if trial is not None:
            trial.ready()
        require(index == 6 and not pending and not attempt and native is None, 'CONTROLLER_INCOMPLETE')
        suffix.finish()
        return suffix

    def step(self, row):
        q = self.samples.pop(row['sim_ns'], None)
        require(q is None or row['q'] == q, 'CONTROLLER_FEEDBACK')

    def finish(self):
        require(not self.samples, 'CONTROLLER_MISSING_FEEDBACK')
