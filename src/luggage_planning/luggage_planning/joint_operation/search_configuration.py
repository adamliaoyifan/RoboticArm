"""Mode-selection boundary; legacy library fallback, canonical production profile."""
from dataclasses import dataclass, field
import hashlib

from luggage_planning.joint_operation.orientations import allowed_orientations, check_orientation_backend


@dataclass(frozen=True)
class SearchConfiguration:
    mode: str = 'legacy'
    allowed_orientation_ids: tuple = ('wdh', 'dwh')
    session_max_bytes: int = 1024*1024*1024
    pipeline_mode: str = 'reference'
    placement_policy: str = 'legacy'
    ranker_identity: tuple = field(default=(), repr=False)
    identity_reuse: bool = False
    candidate_expansion: str = 'reference'
    contact_quality_reuse: bool = False
    candidate_group_capacity: int = 4096
    contact_quality_cache_capacity: int = 4096
    prune_certified_layout_ties: bool = field(default=False, repr=False)

    def __post_init__(self):
        if type(self.prune_certified_layout_ties) is not bool:
            raise ValueError('BOOLEAN_LAYOUT_TIE_FLAG_REQUIRED')
        if any(type(v) is not int or not 1 <= v <= 65536 for v in
               (self.candidate_group_capacity, self.contact_quality_cache_capacity)):
            raise ValueError('BOUNDED_REUSE_CAPACITY_REQUIRED')
        if self.candidate_expansion not in ('reference', 'demand'):
            raise ValueError('UNKNOWN_CANDIDATE_EXPANSION')
        if self.candidate_expansion == 'demand' and self.placement_policy != 'priority':
            raise ValueError('DEMAND_EXPANSION_REQUIRES_PRIORITY')
        if type(self.identity_reuse) is not bool or type(self.contact_quality_reuse) is not bool:
            raise ValueError('BOOLEAN_REUSE_FLAGS_REQUIRED')
        if self.placement_policy not in ('legacy', 'priority'):
            raise ValueError('UNKNOWN_PLACEMENT_POLICY')
        if self.placement_policy == 'priority' and self.mode not in ('batched', 'canonical'):
            raise ValueError('PRIORITY_PLACEMENT_REQUIRES_BATCHED_SEARCH')
        from .pipeline_configuration import PipelineConfiguration
        PipelineConfiguration(self.pipeline_mode)
        if self.mode not in ('legacy', 'shared', 'joint', 'batched', 'canonical'):
            raise ValueError('UNKNOWN_OPERATION_SEARCH_MODE')
        object.__setattr__(self, 'allowed_orientation_ids', allowed_orientations(self.allowed_orientation_ids))
        check_orientation_backend(self.allowed_orientation_ids, native_ranker=not self.ranker_identity)
        if type(self.session_max_bytes) is not int or self.session_max_bytes < 1:
            raise ValueError('POSITIVE_SESSION_RESOURCE_LIMIT_REQUIRED')

    @property
    def identity(self):
        # Keep the established OFF identity byte-for-byte; ON is a distinct
        # search policy and must never alias its request/session ownership.
        identity = repr((self, self.ranker_identity)) if self.ranker_identity else repr(self)
        if self.prune_certified_layout_ties:
            identity = repr((identity, ('prune_certified_layout_ties', True)))
        return hashlib.sha256(identity.encode()).hexdigest()


def create_search(configuration, endpoints, connections, certification, *, phase_factory, **kwargs):
    from luggage_planning.joint_operation.planner import JointOperationPlanner
    from luggage_planning.joint_operation.shared_planner import SharedOperationPlanner
    from luggage_planning.joint_operation.joint_planner import JointSearchPlanner
    from luggage_planning.joint_operation.batched_planner import BatchedSearchPlanner
    from luggage_planning.joint_operation.preparation_search_policy import (
        LegacyPreparationSearch, SharedPreparationSearch, JointPreparationSearch, BatchedPreparationSearch, CanonicalPreparationSearch,
    )
    if configuration.mode == 'legacy':
        return JointOperationPlanner(endpoints, connections, certification, **kwargs), LegacyPreparationSearch(configuration)
    cls, policy = dict(shared=(SharedOperationPlanner, SharedPreparationSearch),
                       joint=(JointSearchPlanner, JointPreparationSearch),
                       batched=(BatchedSearchPlanner, BatchedPreparationSearch),
                       canonical=(BatchedSearchPlanner, CanonicalPreparationSearch))[configuration.mode]
    planner = cls(endpoints, connections, certification, phase_port=phase_factory(),
                session_max_bytes=configuration.session_max_bytes,
                content_reuse=configuration.pipeline_mode != 'reference', identity_reuse=configuration.identity_reuse, **kwargs)
    planner.placement_policy = configuration.placement_policy
    planner.prune_certified_layout_ties = configuration.prune_certified_layout_ties
    return planner, policy(configuration)
