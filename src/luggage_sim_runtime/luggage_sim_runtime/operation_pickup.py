"""Observed pickup preparation for the existing explicitly authorized cycle.

Owns observation joins, map leases and optional pre-pick recovery. Physics spawn
and complete-operation execution remain with the cycle driver. Online geometry
comes only from detector/domain/map owners, never the spawner response.
"""
import json
from dataclasses import replace
import os
from pathlib import Path
import time

from rclpy.action import ActionClient
from luggage_msgs.action import ExecutePickupViewV2
from luggage_msgs.srv import DetectLuggage, PrepareJointOperationV2, ReprepareAfterPickupViewV2
from luggage_planning.joint_operation.pickup_recovery import (
    PickupPreparationAttempt, PickupPreparationRecovery, PickupRecoveryPorts, PickupRecoverySettings,
)
from luggage_sim_runtime.operation_readiness import wait_observed_detection
from luggage_perception.declared_size import witnessed_receipt
from luggage_sim_runtime.selected_suction_capture import SelectedSuctionCapture


JOINTS = tuple('elfin_joint%d'%i for i in range(1, 7))


class ObservedPickupPreparation:
    def __init__(self, host, config_path=None):
        self.host = host
        # Eval-only witness of the perception declared-size fixture
        # (luggage_perception.declared_size); None on the online path.
        self.declared_size = None
        capture_enabled = bool(os.environ.get('ELFIN_SUCTION_INPUT_CAPTURE'))
        self.selected_input_capture = SelectedSuctionCapture(host,
            enabled=capture_enabled, call=host.call if capture_enabled else None, record=host.record)
        self.settings = None
        self.allowance = None
        self.container_tried = set()
        self._pickup_dispatched = 0
        self.view_action = self.continuation = None
        if config_path:
            raw = Path(config_path).read_bytes()
            self.settings = PickupRecoverySettings.from_record(json.loads(raw))
            host.record('pickup_recovery_config.json', raw)
            if self.settings.max_extra_view_motions:
                self.view_action = ActionClient(host, ExecutePickupViewV2, '/joint_operation/execute_pickup_view')
                self.continuation = host.create_client(ReprepareAfterPickupViewV2,
                    '/joint_operation/continue_after_pickup_view')

    def observe(self, *, deadline=None, after_stamp_ns=None):
        host = self.host
        limit = time.monotonic()+30. if deadline is None else deadline
        detection, domain = wait_observed_detection(
            lambda remaining: host.call(host.detect, DetectLuggage.Request(), 'detect',
                timeout=remaining, deadline=limit), lambda: host.domain, deadline=limit,
            after_stamp_ns=after_stamp_ns)
        host.record('top_domain', domain)
        if host.pickup_capture is not None:
            host.pickup_capture_count += 1
            stamp = domain.header.stamp
            receipt = host.pickup_capture.write(
                host.folder/('pickup_acquisition_'+str(host.pickup_capture_count)),
                stamp.sec*10**9+stamp.nanosec, required_topics=host.pickup_capture_required)
            host.record('pickup_acquisition_receipt', json.dumps(receipt).encode())
            host.pickup_capture_active = False
        for key, message in host.images.items(): host.record('detection_'+key, message)
        # Freeze the passive input ring before a diagnostic RPC can wait. Its
        # finite retention must not be consumed while the exact owner is read.
        self.selected_input_capture.capture(detection, domain, deadline=limit)
        return self._witness_declared_size(detection), domain

    def _witness_declared_size(self, detection):
        """Check the perception declared-size fixture reached this observation."""
        witness = self.declared_size
        if witness is None:
            return detection
        if witness.payload is None:
            raise RuntimeError('DECLARED_SIZE_GROUND_TRUTH_MISSING')
        # The latest message describes the box spawned in the current cycle only.
        if not witness.received_at >= self.host.cycles[-1]['begin']:
            raise RuntimeError('DECLARED_SIZE_GROUND_TRUTH_STALE')
        receipt = witnessed_receipt(detection, witness.payload)
        self.host.record('declared_size.json', json.dumps(dict(receipt,
            ground_truth_messages=witness.count)).encode())
        return detection

    def prepare_on_map(self, detection, domain, *, task_mode=None, deadline=None):
        host = self.host
        with host.map_session.pin_identity(deadline=deadline) as identity:
            return self.prepare_from_observation(detection, domain, identity,
                                                  task_mode=task_mode, deadline=deadline)

    def prepare_from_observation(self, detection, domain, identity, *, slots=(), task_mode=None, deadline=None):
        host = self.host
        joint = host.joint; host.record('prepare_joints', joint)
        positions = dict(zip(joint.name, joint.position))
        budget = float(host.launch['resolved']['operation_prepare_budget_s'])
        if deadline is not None: budget = min(budget, max(0., deadline-time.monotonic()))
        request = PrepareJointOperationV2.Request(request_id='observed-'+str(time.time_ns()),
            observation_id=domain.domain_sha256, detection=detection, generation=domain.generation,
            geometry_hash=identity.geometry_hash, expected_map_revision=identity.map_revision,
            expected_map_epoch=str(identity.epoch), expected_model_sha256=host.launch['model_sha256'],
            robot_state_stamp_valid=True,
            robot_state_stamp_ns=joint.header.stamp.sec*10**9+joint.header.stamp.nanosec,
            start_joints=[positions[name] for name in JOINTS], candidate_limit=int(host.launch['resolved'].get('operation_candidate_limit',8)),
            placement_task_mode=task_mode or '', budget_s=budget)
        from luggage_planning.place.place_service import pose_message
        request.slots = [pose_message(dict(contract_version=2, kind='pose', frame_id='container_link', length_unit='m',
            stamp_ns=0, time_basis='scene', scene_revision=host.launch['scene_revision'], request_id=request.request_id,
            reference='box_center', orientation_semantics='box_axis_pi', position=slot.translation,
            quaternion_xyzw=slot.quaternion_xyzw)) for slot in slots]
        prepared = host.call(host.prepare, request, 'prepare', timeout=budget+10., deadline=deadline)
        trace = host.folder/'prepare_trace.json'
        if trace.exists(): trace = host.folder/('prepare_trace_'+request.request_id+'.json')
        trace.write_text(prepared.trace_json+'\n')
        return PickupPreparationAttempt(request, prepared, detection, domain)

    def execute_view(self, goal, deadline):
        host = self.host
        if self.allowance is not None:
            if (not getattr(host, 'prepick_safe_empty', False)
                    or time.monotonic() >= self.allowance.deadline
                    or self.allowance.used >= self.allowance.limit):
                raise RuntimeError('PICKUP_RECOVERY_REQUIRES_EMPTY_TASK_ALLOWANCE')
        # A box may have a longer recovery allowance than one runtime action.
        # Use the same resolved limit that configures the runtime server; keep
        # the original task deadline and ledger budget across subsequent views.
        now = time.monotonic()
        requested_s = goal.budget_s
        runtime_limit_s = float(host.launch['resolved']['operation_execution_budget_s'])
        goal.budget_s = min(requested_s, runtime_limit_s, max(0., deadline-now))
        action_deadline = min(deadline, now+goal.budget_s)
        host.record('pickup_view_budget.json', json.dumps(dict(
            requested_s=requested_s, runtime_limit_s=runtime_limit_s,
            action_budget_s=goal.budget_s, task_deadline_monotonic=deadline,
            action_deadline_monotonic=action_deadline)).encode())
        if host.pickup_capture is not None: host.pickup_capture_active = True
        wrapped = host.action(self.view_action, goal, 'pickup_extra_view',
                              goal.budget_s, deadline=action_deadline)
        dispatched = wrapped.result.dispatched_motions
        if self.allowance is not None:
            if not self._pickup_dispatched <= dispatched <= self.allowance.limit:
                raise RuntimeError('PICKUP_RECOVERY_DISPATCH_COUNTER_INVALID')
            delta = dispatched-self._pickup_dispatched
            if self.allowance.used+delta > self.allowance.limit:
                raise RuntimeError('PICKUP_RECOVERY_SHARED_MOTION_LIMIT_EXCEEDED')
            self.allowance.used += delta
            self._pickup_dispatched = dispatched
        return wrapped

    def continue_after(self, request, deadline):
        return self.host.call(self.continuation, request, 'pickup_continue',
            timeout=max(0., deadline-time.monotonic()), deadline=deadline)

    def plan(self, *, task_mode=None):
        existing = self.allowance
        limit = (existing.deadline if existing is not None
                 and existing.task_id == self.host.pickup_task_id else None)
        if limit is not None and time.monotonic() >= limit:
            raise TimeoutError('PICKUP_TASK_RECOVERY_DEADLINE')
        detection, domain = self.observe(**({} if limit is None else dict(deadline=limit)))
        initial = self.prepare_on_map(detection, domain, task_mode=task_mode,
                                     **({} if limit is None else dict(deadline=limit)))
        ports = PickupRecoveryPorts(self.execute_view,
            lambda stamp, deadline: self.observe(deadline=deadline, after_stamp_ns=stamp),
            self.continue_after,
            lambda detected, observed, deadline: self.prepare_on_map(detected, observed,
                task_mode=task_mode, deadline=deadline))
        task_id = self.host.pickup_task_id
        deadline = None
        settings = self.settings
        if settings is not None and settings.max_extra_view_motions:
            from luggage_planning.joint_operation.container_observation import RecoveryAllowance
            if self.allowance is None or self.allowance.task_id != task_id:
                self.container_tried.clear()
                self._pickup_dispatched = 0
                self.allowance = RecoveryAllowance(task_id,
                    time.monotonic()+settings.total_recovery_budget_s, settings.max_extra_view_motions)
                self.host.record('pickup_recovery_opened.json', json.dumps(dict(
                    task_id=task_id, deadline_monotonic=self.allowance.deadline,
                    shared_motion_limit=self.allowance.limit)).encode())
            deadline = self.allowance.deadline
            if settings.max_container_view_jobs:
                from luggage_sim_runtime.operation_container_observation import recover_container
                initial = recover_container(self, initial, self.allowance,
                    settings.max_container_view_jobs, task_mode=task_mode)
            # Runtime's pickup ledger retains its own counter. Container motion
            # has consumed part of the same allowance, so expose only its share.
            remaining = max(0, self.allowance.limit-(self.allowance.used-self._pickup_dispatched))
            settings = replace(settings, max_extra_view_motions=remaining,
                               max_container_view_jobs=0)
        workflow = PickupPreparationRecovery(settings, ports, record=self.host.record, clock=time.monotonic)
        return workflow.run(initial, pickup_task_id=task_id, deadline=deadline)
