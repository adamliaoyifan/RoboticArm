"""Read-only phase-local witnesses, independent of whole-operation success.

Only the complete-operation certifier can authorize a plan. These records may
contain verified branches even when other seeds were not processed.
"""
from dataclasses import dataclass
import hashlib
import json
import math
import time

from luggage_planning.joint_operation.contracts import OPERATION_JOINTS
from luggage_planning.joint_operation.endpoints import build_local_query, _path_rows
from luggage_planning.joint_operation.rpc import OperationRpc
from luggage_planning.joint_operation.search_types import LocalBranchWitness


def message_value(value):
    """Exact semantic ROS input; serialization padding is not checker input."""
    from luggage_planning.joint_operation.search_keys import scalar_value
    value=scalar_value(value)
    if hasattr(value, 'get_fields_and_field_types'):
        return tuple((name, message_value(getattr(value, name)))
                     for name in value.get_fields_and_field_types())
    if isinstance(value, (str, bytes, bool, int, float)) or value is None:
        return value
    return tuple(message_value(item) for item in value)


def build_phase_query(candidate, phase, *, request_id, budget_s,
                      seed_indices=tuple(range(8)), max_branches=2, scene_identity=None):
    from luggage_msgs.srv import CheckGraspLocalPaths, CheckOperationLocalPhaseV1
    if phase not in ('PICK', 'PLACE'):
        raise ValueError('PICK_OR_PLACE_REQUIRED')
    indices = tuple(seed_indices)
    if (not indices or len(set(indices)) != len(indices)
            or any(type(i) is not int or not 0 <= i < 8 for i in indices)
            or type(max_branches) is not int or not 1 <= max_branches <= 2):
        raise ValueError('INVALID_SEED_OR_BRANCH_BUDGET')
    old = build_local_query(candidate, service=CheckGraspLocalPaths,
        request_id=request_id, budget_s=budget_s, place_only=phase == 'PLACE')
    query = CheckOperationLocalPhaseV1.Request()
    query.request_id, query.model_sha256 = request_id, old.model_sha256
    query.phase, query.scene = phase, old.scene
    query.box_from_tcp, query.box_wdh = old.box_from_tcp, old.box_wdh
    query.pickup_departure = old.pickup_departure
    if phase == 'PICK':
        query.box_world, query.entry_world, query.exit_world = (
            old.pick_box_world, old.pick_approach_world, old.pick_lift_world)
        query.entry_seed_joints_flat = old.pick_entry_seed_joints_flat
    else:
        query.box_world, query.entry_world, query.exit_world = (
            old.place_box_world, old.place_entry_world, old.place_retreat_world)
        query.entry_seed_joints_flat = old.place_entry_seed_joints_flat
    query.seed_indices, query.max_branches, query.budget_s = list(indices), max_branches, budget_s
    # Seed/config/budget identify an attempt, not the validity of its witnesses.
    consumed = tuple((name, ('semantic-scene-v2', scene_identity(query.scene))
        if name == 'scene' and scene_identity is not None else message_value(getattr(query, name))) for name in (
        'model_sha256', 'phase', 'scene', 'box_world', 'box_from_tcp',
        'entry_world', 'exit_world', 'box_wdh', 'pickup_departure'))
    query.snapshot_id = hashlib.sha256(repr((candidate.scenes.base_identity, consumed)).encode()).hexdigest()
    return query


@dataclass(frozen=True)
class PhaseLocalEvidence:
    request_id: str
    snapshot_id: str
    model_sha256: str
    phase: str
    branches: tuple = ()
    processed_seed_indices: tuple = ()
    complete: bool = False
    reason: str = 'UNCOMPUTED'
    elapsed_s: float = 0.

    @property
    def valid(self):
        return bool(self.branches)


def phase_evidence(response, query, *, deadline, cancelled=lambda: False, clock=time.monotonic):
    def refused(reason):
        return PhaseLocalEvidence(query.request_id, query.snapshot_id, query.model_sha256,
                                  query.phase, reason=reason)
    if cancelled() or clock() >= deadline:
        return refused('CANCELLED_OR_DEADLINE')
    names = ('request_id', 'snapshot_id', 'model_sha256', 'phase')
    if any(getattr(response, name) != getattr(query, name) for name in names):
        return refused('LOCAL_PHASE_IDENTITY_MISMATCH')
    if response.reason not in ('LOCAL_PHASE_VALID', 'NO_LOCAL_BRANCH', 'DEADLINE', 'BRANCH_LIMIT'):
        return refused(str(response.reason))
    try:
        processed = tuple(int(index) for index in response.processed_seed_indices)
        expected = tuple(query.seed_indices)
        if (processed != expected[:len(processed)] or len(processed) > len(expected)
                or bool(response.complete) != (processed == expected)
                or not math.isfinite(response.elapsed_s) or response.elapsed_s < 0
                or len(response.branches) > query.max_branches):
            raise ValueError('INVALID_PHASE_PROGRESS')
        if (response.reason == 'LOCAL_PHASE_VALID' and (not response.complete or not response.branches)
                or response.reason == 'NO_LOCAL_BRANCH' and (not response.complete or response.branches)
                or response.reason == 'BRANCH_LIMIT' and
                    (response.complete or len(response.branches) != query.max_branches)):
            raise ValueError('INVALID_PHASE_COMPLETION_REASON')
        branches, seen = [], set()
        for branch in response.branches:
            index = int(branch.seed_index)
            if index not in processed or index in seen:
                raise ValueError('BRANCH_WITHOUT_COMPLETED_SEED')
            seen.add(index)
            branches.append(LocalBranchWitness(query.phase, _path_rows(branch.incoming),
                _path_rows(branch.outgoing), OPERATION_JOINTS, (index,), (query.request_id,)))
    except (TypeError, ValueError) as error:
        return refused('INVALID_LOCAL_PHASE_WITNESS:'+str(error))
    # Validation itself is included in the deadline; no late evidence enters a session.
    if cancelled() or clock() >= deadline:
        return refused('CANCELLED_OR_DEADLINE')
    return PhaseLocalEvidence(query.request_id, query.snapshot_id, query.model_sha256,
        query.phase, tuple(branches), processed, bool(response.complete),
        str(response.reason), float(response.elapsed_s))


class NativeOperationPhasePort:
    """Single-flight phase transport retaining raw late responses for evidence."""
    accepts_prepared_query = True

    def __init__(self, node, *, max_query_s=2., recorder=None):
        from luggage_msgs.srv import CheckOperationLocalPhaseV1
        if not math.isfinite(max_query_s) or not 0 < max_query_s <= 10:
            raise ValueError('max_query_s must be in (0,10]')
        self.client = node.create_client(CheckOperationLocalPhaseV1, '/joint_operation/check_local_phase')
        self.max_query_s, self.recorder = max_query_s, recorder
        self.submitted_calls = 0
        self.rpc = OperationRpc(self._record)

    def _record(self, kind, value):
        if kind == 'local_phase_request':
            self.submitted_calls += 1
        if self.recorder:
            from rclpy.serialization import serialize_message
            self.recorder(kind, value if isinstance(value, bytes) else serialize_message(value))

    def solve_phase(self, candidate, phase, *, request_id, deadline, cancelled,
                    seed_indices=tuple(range(8)), max_branches=2, query_budget_s=None, prepared_query=None):
        budget = min(self.max_query_s, deadline-time.monotonic())
        if query_budget_s is not None:
            if not math.isfinite(query_budget_s) or query_budget_s <= 0:
                raise ValueError('POSITIVE_NATIVE_PHASE_ALLOWANCE_REQUIRED')
            budget = min(budget, query_budget_s)
        if cancelled() or budget <= 0:
            return PhaseLocalEvidence(request_id, '', candidate.scenes.pick.model_hash,
                                      phase, reason='CANCELLED_OR_DEADLINE')
        query = prepared_query
        if query is None:
            query = build_phase_query(candidate, phase, request_id=request_id, budget_s=budget,
                                      seed_indices=seed_indices, max_branches=max_branches)
        elif (query.request_id != request_id or query.phase != phase
              or query.model_sha256 != candidate.scenes.pick.model_hash
              or tuple(query.seed_indices) != tuple(seed_indices) or query.max_branches != max_branches):
            raise ValueError('PREPARED_PHASE_IDENTITY_MISMATCH')
        # Transport receives a private decoded copy. The retained template is
        # immutable CDR, so adjusting the actual allowance cannot poison reuse.
        query.budget_s = budget
        self.rpc.cancelled = cancelled
        began = time.monotonic()
        try:
            response = self.rpc.call(self.client, query, deadline, 'local_phase')
            result = phase_evidence(response, query, deadline=deadline, cancelled=cancelled)
        except (TimeoutError, RuntimeError) as error:
            result = PhaseLocalEvidence(query.request_id, query.snapshot_id, query.model_sha256,
                                       phase, reason=str(error))
        self._record('local_phase_terminal', json.dumps(dict(request_id=query.request_id,
            snapshot_id=query.snapshot_id, reason=result.reason, complete=result.complete,
            elapsed_s=time.monotonic()-began, valid_branches=len(result.branches))).encode())
        return result
