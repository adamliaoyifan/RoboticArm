"""Immutable request-local search records; no ROS, maps or execution ownership.

Coordinates in placement proposals are container-absolute settled poses. Size
fields remain dimensions. Heavy snapshots, bound geometry and paths are held by
reference; only SearchSession may replace records or change their lifecycle.
"""
from dataclasses import dataclass
from .immutable_joint_path import ImmutableJointPath
from enum import Enum
import hashlib
import math

from luggage_planning.joint_operation.contracts import OperationIdentity, OPERATION_JOINTS
from luggage_planning.joint_operation.orientations import OrientationId, allowed_orientations
from luggage_planning.placement_prior.contracts import Snapshot, Transform, finite_tuple


class ResultState(str, Enum):
    UNCOMPUTED = 'uncomputed'
    RUNNING = 'running'
    VALID = 'valid'
    REJECTED = 'rejected'
    INCOMPLETE = 'incomplete'
    INVALIDATED = 'invalidated'


class WorkKind(str, Enum):
    ADMISSION = 'admission'
    SCENES = 'scenes'
    LOCAL_PICK = 'local_pick'
    LOCAL_PLACE = 'local_place'
    ALIGN = 'align'
    CARRY = 'carry'
    ASSEMBLE = 'assemble'
    CERTIFY = 'certify'
    ATLAS = 'atlas'
    IK = 'ik'
    PATH_CHECK = 'path_check'


@dataclass(frozen=True)
class SearchContext:
    identity: OperationIdentity
    snapshot: Snapshot
    start_joints: tuple
    tool_identity: str
    allowed_orientation_ids: tuple
    policy_identity: str
    deadline: float
    manual_side_pose: Transform | None = None

    def __post_init__(self):
        if type(self.identity) is not OperationIdentity or type(self.snapshot) is not Snapshot:
            raise ValueError('TYPED_FROZEN_SEARCH_INPUTS_REQUIRED')
        snapshot = self.snapshot
        identity = self.identity
        if ((snapshot.model_hash, snapshot.geometry_hash, snapshot.map_revision, snapshot.scene_revision) !=
                (identity.model_sha256, identity.geometry_hash, identity.map_revision, identity.scene_revision)
                or hashlib.sha256(repr(snapshot.identity).encode()).hexdigest() != identity.snapshot_id):
            raise ValueError('SEARCH_CONTEXT_SNAPSHOT_IDENTITY_MISMATCH')
        if not self.tool_identity or not self.policy_identity or not math.isfinite(self.deadline):
            raise ValueError('EXPLICIT_SEARCH_POLICY_TOOL_AND_DEADLINE_REQUIRED')
        object.__setattr__(self, 'start_joints', finite_tuple(self.start_joints, 6, 'start_joints'))
        object.__setattr__(self, 'allowed_orientation_ids', allowed_orientations(self.allowed_orientation_ids))


@dataclass(frozen=True)
class PlacementProposal:
    proposal_id: str
    container_from_settled_box: Transform
    orientation_id: OrientationId
    support_identity: str
    sources: frozenset
    layout_features: tuple = ()

    def __post_init__(self):
        if not self.proposal_id or not self.support_identity or type(self.container_from_settled_box) is not Transform:
            raise ValueError('EXACT_PLACEMENT_POSE_AND_SUPPORT_REQUIRED')
        object.__setattr__(self, 'orientation_id', OrientationId(self.orientation_id))
        object.__setattr__(self, 'sources', frozenset(self.sources))
        object.__setattr__(self, 'layout_features', tuple(self.layout_features))
        if not self.sources or any(not isinstance(source, str) or not source for source in self.sources):
            raise ValueError('PLACEMENT_PROVENANCE_REQUIRED')


@dataclass(frozen=True)
class BoundAlternative:
    alternative_id: str
    placement_ref: str
    grasp_identity: str
    geometry: object  # Existing immutable BoundCandidateGeometry, held once.
    admission_ref: str = ''
    phase_scenes_ref: str = ''
    branch_refs: tuple = ()

    def __post_init__(self):
        from luggage_planning.joint_operation.candidate_geometry import BoundCandidateGeometry
        if (not self.alternative_id or not self.placement_ref or not self.grasp_identity
                or type(self.geometry) is not BoundCandidateGeometry):
            raise ValueError('BOUND_ALTERNATIVE_REFERENCES_AND_GEOMETRY_REQUIRED')
        object.__setattr__(self, 'branch_refs', tuple(self.branch_refs))


@dataclass(frozen=True)
class LocalBranchWitness:
    phase: str
    incoming: tuple
    outgoing: tuple
    joint_names: tuple
    seed_indices: tuple
    validation_sources: tuple

    def __post_init__(self):
        from luggage_planning.joint_operation.planner import geometric_rows
        if self.phase not in ('PICK', 'PLACE') or tuple(self.joint_names) != OPERATION_JOINTS:
            raise ValueError('LOCAL_WITNESS_PHASE_AND_CANONICAL_JOINTS_REQUIRED')
        for name in ('incoming', 'outgoing'):
            object.__setattr__(self, name, ImmutableJointPath(geometric_rows(getattr(self, name))))
        if self.incoming[-1] != self.outgoing[0]:
            raise ValueError('LOCAL_WITNESS_CONTACT_DISCONTINUITY')
        for name in ('joint_names', 'seed_indices', 'validation_sources'):
            object.__setattr__(self, name, tuple(getattr(self, name)))
        if (not self.seed_indices or any(type(i) is not int or not 0 <= i < 8 for i in self.seed_indices)
                or not self.validation_sources):
            raise ValueError('LOCAL_WITNESS_VALIDATION_PROVENANCE_REQUIRED')

    @property
    def path_identity(self):
        # Never normalize winding or merge approximately equal contact q.
        return self.phase, self.joint_names, tuple(self.incoming), tuple(self.outgoing)


@dataclass(frozen=True)
class WorkItem:
    item_id: str
    kind: WorkKind
    witness_key: str
    attempt_key: str
    dependency_refs: tuple
    group: tuple
    alternative_ref: str
    attempt_scope: tuple
    state: ResultState = ResultState.UNCOMPUTED
    enqueue_order: int = 0

    def __post_init__(self):
        if not all((self.item_id, self.witness_key, self.attempt_key, self.alternative_ref)):
            raise ValueError('WORK_IDENTITY_REQUIRED')
        object.__setattr__(self, 'kind', WorkKind(self.kind))
        object.__setattr__(self, 'state', ResultState(self.state))
        for name in ('dependency_refs', 'group', 'attempt_scope'):
            object.__setattr__(self, name, tuple(getattr(self, name)))


@dataclass(frozen=True)
class WorkResult:
    result_id: str
    witness_key: str
    attempt_key: str
    state: ResultState
    payload: object
    search_complete: bool
    rejection_scope: tuple
    reason: str
    elapsed_s: float
    producer_request_id: str
    source_refs: tuple

    def __post_init__(self):
        object.__setattr__(self, 'state', ResultState(self.state))
        for name in ('rejection_scope', 'source_refs'):
            object.__setattr__(self, name, tuple(getattr(self, name)))
        if (not all((self.result_id, self.witness_key, self.attempt_key, self.producer_request_id))
                or type(self.search_complete) is not bool or not math.isfinite(self.elapsed_s)
                or self.elapsed_s < 0):
            raise ValueError('WORK_RESULT_IDENTITY_AND_TIMING_REQUIRED')
        if self.state is ResultState.REJECTED and (not self.rejection_scope or not self.reason):
            raise ValueError('EXPLICIT_REJECTION_SCOPE_REQUIRED')


@dataclass(frozen=True)
class CertifiedIncumbent:
    plan: object
    certification_identity: tuple
    layout_score: tuple
    source_refs: tuple
    dependency_refs: tuple
    adopted_direct_dependencies: tuple = ()

    def __post_init__(self):
        from luggage_planning.joint_operation.contracts import JointOperationPlan
        if (type(self.plan) is not JointOperationPlan or not self.plan.plan_digest
                or not self.plan.certificate_id or self.plan.certificate_id == 'pending-native-certification'):
            raise ValueError('COMPLETE_CERTIFIED_INCUMBENT_REQUIRED')
        for name in ('certification_identity', 'layout_score', 'source_refs', 'dependency_refs'):
            object.__setattr__(self, name, tuple(getattr(self, name)))
        if not self.certification_identity or not self.source_refs:
            raise ValueError('INCUMBENT_CERTIFICATE_AND_SOURCE_IDENTITY_REQUIRED')
