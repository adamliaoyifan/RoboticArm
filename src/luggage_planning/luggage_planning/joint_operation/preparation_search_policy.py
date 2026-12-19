"""Preparation/search boundary selected once by the configuration factory."""
from dataclasses import replace

from luggage_planning.joint_operation.contracts import _same_pose
from luggage_planning.joint_operation.orientations import check_orientation_backend, placement_orientation
from luggage_planning.joint_operation.search_configuration import SearchConfiguration
from luggage_planning.joint_operation.search_types import SearchContext


class LegacyPreparationSearch:
    def __init__(self, configuration=None):
        self.configuration = configuration or SearchConfiguration()
        self._directed_target = None

    def for_target(self, target, *, native_ranker=True):
        """Pin this request to one catalog entry without changing automatic search."""
        orientations = (placement_orientation(target.container_from_box),)
        check_orientation_backend(orientations, native_ranker=native_ranker)
        configuration = replace(self.configuration, allowed_orientation_ids=orientations)
        policy = type(self)(configuration)
        policy._directed_target = target
        return policy

    def make_schedule(self, **kwargs):
        from luggage_planning.joint_operation.search_schedule import SearchSchedule
        return SearchSchedule(**kwargs)

    def candidate_source(self, rows, *, screen, materialize, **ignored):
        def serial():
            try:
                for row in rows:
                    if row is not None and screen(row):
                        candidate = materialize(row)
                        if candidate is not None: yield candidate
            finally:
                close=getattr(rows,'close',None)
                if close is not None: close()
        return serial()

    def rejects_layout_before_admission(self, source, row):
        return False

    def rejects_layout_prefix(self, source, prefix, candidate_id, *, stage, required_prefixes=()):
        return False

    def rejects_layout_group(self, source, prefix, group_id, *, group_size, required_prefixes,
                             stage='frontier_row_pre_admission'):
        return False

    def compact_placements(self, *args, **kwargs):
        from .placement_frontier import compact_placements
        return compact_placements(*args, nominal_anchors=self.configuration.placement_policy=='priority', **kwargs)

    def allows(self, placement):
        target = self._directed_target
        if target is not None:
            if (target.slot_id != placement.slot_id or target.critical_box_poses != placement.critical_box_poses
                    or not _same_pose(target.container_from_box, placement.container_from_box)):
                raise ValueError('STUDY_TARGET_MISMATCH')
            return True
        return placement_orientation(placement.container_from_box) in self.configuration.allowed_orientation_ids

    def candidate_deadline(self, schedule, planning_deadline):
        return min(schedule.current_candidate_deadline, schedule.improvement_deadline, planning_deadline)

    def charge_native(self, schedule):
        return schedule.take('native')

    def native_opportunity(self, schedule, region):
        schedule.native_regions.add(region)

    def augment(self, atlas, candidate, **kwargs):
        return atlas.augment(candidate, **kwargs)

    def configure_atlas(self, planner, atlas):
        pass

    def schedule_inputs(self, schedule, ranking):
        return dict(schedule=schedule) if ranking is not None else {}

    def planner_inputs(self, identity, snapshot, start, deadline):
        return {}


class SharedPreparationSearch(LegacyPreparationSearch):
    def planner_inputs(self, identity, snapshot, start, deadline):
        return dict(search_context=SearchContext(identity, snapshot, start,
            identity.contact_model_hash, self.configuration.allowed_orientation_ids,
            self.configuration.identity, deadline))


class JointPreparationSearch(SharedPreparationSearch):
    def schedule_inputs(self, schedule, ranking):
        return dict(schedule=schedule)

    def candidate_deadline(self, schedule, planning_deadline):
        return min(schedule.active_deadline, schedule.improvement_deadline, planning_deadline)

    def charge_native(self, schedule):
        # Charge only when a bound candidate starts its first native work.
        return True

    def native_opportunity(self, schedule, region):
        pass

    def augment(self, atlas, candidate, **kwargs):
        # The joint candidate coroutine resumes the identical atlas algorithm.
        return candidate, ()

    def configure_atlas(self, planner, atlas):
        planner.atlas_provider = atlas


class BatchedPreparationSearch(JointPreparationSearch):
    def rejects_layout_before_admission(self, source, row):
        return source.reject_dominated(row, stage='pre_admission')

    def rejects_layout_prefix(self, source, prefix, candidate_id, *, stage, required_prefixes=()):
        return source.reject_prefix(prefix, candidate_id, stage=stage, required_prefixes=required_prefixes)

    def rejects_layout_group(self, source, prefix, group_id, *, group_size, required_prefixes,
                             stage='frontier_row_pre_admission'):
        return source.reject_prefix(prefix, group_id, stage=stage,
            required_prefixes=required_prefixes, group_size=group_size)

    def make_schedule(self, **kwargs):
        from luggage_planning.joint_operation.batch_schedule import BatchSearchSchedule
        return BatchSearchSchedule(**kwargs)

    def candidate_source(self, rows, **kwargs):
        from luggage_planning.joint_operation.position_batches import PositionBatchSource
        return PositionBatchSource(rows, resumable=self.configuration.placement_policy=='priority', **kwargs)


class CanonicalPreparationSearch(BatchedPreparationSearch):
    """Experimental composition: one phase authority and actual-layer credits."""
    def make_schedule(self, **kwargs):
        from .layer_budget_schedule import LayerBudgetSchedule
        return LayerBudgetSchedule(**kwargs)

    def compact_placements(self, *args, **kwargs):
        from .placement_frontier import compact_placements
        return compact_placements(*args, rebind_support=True, nominal_anchors=self.configuration.placement_policy=='priority', **kwargs)
