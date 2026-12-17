"""Bounded exact-position batches. Geometry admission is not motion validity."""
from .bound_alternative_storage import BoundAlternativeStorage, FrozenScoreStorage
from .trace_store import append_snapshot
from .layout_bounds import strictly_dominated_prefix, dominated_or_tied_layout
from .tracked_memory import TrackedDict, TrackedList, TrackedRecord, TrackedSet

from dataclasses import dataclass, field, fields
from .position_ranking import (
    PositionObservation, PositionRankingError, layout_order, policy_order, ranking_window,
)
from luggage_planning.joint_operation.search_keys import input_key
from luggage_planning.joint_operation.orientations import search_orientation


@dataclass(slots=True)
class PositionOptions(TrackedRecord):
    key: tuple
    score: tuple
    order: int
    alternatives: BoundAlternativeStorage | list = field(default_factory=BoundAlternativeStorage)
    cursors: tuple | list = ()
    alternative_scores: FrozenScoreStorage | list = field(default_factory=FrozenScoreStorage)
    alternative_order: tuple = ()
    first_spent_s: float = 0.
    retry_spent_s: float = 0.
    restarted_indices: frozenset = frozenset()
    layer: str = "floor"
    layout_tie_pruned: bool = False
    binding_keys: list = field(default_factory=TrackedList)

    @property
    def ranking_id(self):
        index = self.alternative_order[0] if self.alternative_order else 0
        return self.alternatives[index][0].candidate_id

    def append_cursor(self, cursor):
        # Most positions never reach motion search. Allocate mutable cursor
        # storage only on first use, while preserving supplied list aliases.
        if isinstance(self.cursors, tuple):
            self.cursors = TrackedList(self.cursors)
        self.cursors.append(cursor)

    def mark_restarted(self, order):
        self.restarted_indices = frozenset(self.restarted_indices) | {order}


def placement_position_key(pose, support_identity=(), *, manual_side_pose=None):
    """Exact settled centre and stable cuboid orientation, not grasp heading.

    Opposite horizontal headings can realize the same cuboid position. Their
    physical transforms remain distinct bound alternatives and checker inputs.
    No coordinate rounding or joint-path equivalence is introduced here.
    """
    return tuple(pose.translation), search_orientation(pose, manual_side_pose).value, support_identity


class PositionBatchSource:
    def __init__(self, rows, *, key, score, screen, materialize, clock, deadline,
                 cancelled, trace, schedule=None, allowed=None, batch_size=8,
                 visit_items=64, visit_s=5., adjacent_regions=False, area_tolerance_cells=0,
                 layer=lambda row: "floor", resumable=False, optimistic_score=None, position_ranker=None,
                 request_id='', observation=PositionObservation, observed_domain=None):
        self.observed_domain = observed_domain
        self.position_ranker = position_ranker
        self.request_id, self.observation = request_id, observation
        self.ranking_error = None
        self.resumable = resumable
        self.optimistic_score = optimistic_score
        # Installed by the request owner only for lexicographic priority mode.
        self.incumbent_score = lambda: None
        self.prune_certified_layout_ties = False
        self.release_position = lambda position: None
        self.rows = iter(rows)
        self.layer = layer
        self.key, self.score, self.screen, self.materialize = key, score, screen, materialize
        self.clock, self.deadline, self.cancelled = clock, deadline, cancelled
        self.trace, self.schedule, self.allowed = trace, schedule, allowed
        self.batch_size, self.visit_items, self.visit_s = batch_size, visit_items, visit_s
        self.adjacent_regions, self.area_tolerance_cells = adjacent_regions, area_tolerance_cells
        self.positions, self.bindings = TrackedDict(), TrackedSet()
        self.exhausted = False
        self.pending = {}
        self.batch_count = self.raw_count = self.admitted_count = 0
        self.collection_diagnostics = None

    @property
    def done(self):
        return self.exhausted and not self.pending

    def reject_dominated(self, row, *, stage='pre_screen'):
        """Shared preference proof, callable before expensive bound admission.

        The request owner supplies the live incumbent. Missing/equal/better
        bounds stay eligible; this never declares geometric infeasibility.
        """
        if self.allowed is not None and not self.allowed(row):
            return False
        if self.optimistic_score is None:
            return False
        return self.reject_prefix(tuple(self.optimistic_score(row)),
                                  row[0].candidate_id, stage=stage)

    def reject_prefix(self, prefix, candidate_id, *, stage, required_prefixes=(), group_size=None):
        """Prune only when this target AND all dependent proposal bounds lose."""
        incumbent = self.incumbent_score()
        if not strictly_dominated_prefix(prefix, incumbent):
            return False
        if not all(strictly_dominated_prefix(p, incumbent) for p in required_prefixes):
            return False
        detail = dict(candidate_id=candidate_id, prefix=prefix,
                      incumbent_score=incumbent, stage=stage,
                      required_prefixes=required_prefixes,
                      scope='strict_layout_dominance_not_infeasibility')
        if group_size is not None:
            detail.update(unit='proposal_group', group_size=group_size)
        append_snapshot(self.trace, ('position_layout_dominated', detail))
        if self.collection_diagnostics:
            self.collection_diagnostics.emit('layout_pruned', **detail)
        return True

    def reject_certified_layout(self, score, candidate_id, *, stage, position_key=None):
        if not self.prune_certified_layout_ties or self.adjacent_regions:
            return False
        incumbent = self.incumbent_score()
        if not dominated_or_tied_layout(score, incumbent):
            return False
        detail = dict(candidate_id=candidate_id, position_key=position_key,
                      score=tuple(score), incumbent_layout=tuple(incumbent[:-2]),
                      stage=stage, scope='certified_layout_tie_not_infeasibility')
        append_snapshot(self.trace, ('position_layout_tie_pruned', detail))
        if self.collection_diagnostics:
            self.collection_diagnostics.emit('position_layout_tie_pruned', **detail)
        return True

    def prune_pending_ties(self):
        if not self.prune_certified_layout_ties:
            return
        for key, position in tuple(self.pending.items()):
            # A newly appended binding may improve a previously tied position.
            # Never decide from its stale, pre-append best score.
            if position.alternative_scores:
                position.score = min(position.alternative_scores)
            if self.reject_certified_layout(position.score, None,
                    stage='pending_cleanup', position_key=key):
                self.pending.pop(key)
                position.layout_tie_pruned = True
                self.release_position(position)

    def next_batch(self):
        self.prune_pending_ties()
        began = self.clock()
        visit_end = min(self.deadline, began+self.visit_s)
        batch, raw = self.pending, 0
        if self.schedule is not None: self.schedule.generation_deadline = visit_end
        try:
            while (not self.exhausted and raw<self.visit_items
                   and self.clock()<visit_end and not self.cancelled()):
                try: row = next(self.rows)
                except StopIteration:
                    self.exhausted = True
                    break
                raw += 1
                self.raw_count += 1
                if row is None: continue  # Refusal/progress is still a raw visit.
                bound = row[0]
                if self.allowed is not None and not self.allowed(row):
                    self.trace.append(('position_orientation_refused',bound.candidate_id))
                    continue
                if self.reject_dominated(row): continue
                if not self.screen(row): continue
                key = self.key(row)
                scene_identity = (bound.scenes.base_identity, bound.scenes.digests) if hasattr(bound,'scenes') else ()
                binding = input_key('batch-exact-binding', key, scene_identity, tuple(
                    (f.name,getattr(bound,f.name)) for f in fields(bound)
                    if f.name not in ('candidate_id','scenes')))
                if binding in self.bindings:
                    self.trace.append(('position_binding_alias',bound.candidate_id,key))
                    if self.collection_diagnostics:
                        self.collection_diagnostics.emit('binding_alias',candidate_id=bound.candidate_id,position_key=key)
                    continue
                row_score = tuple(self.score(row))
                if self.reject_certified_layout(row_score, bound.candidate_id,
                        stage='batch_enqueue', position_key=key):
                    continue
                self.bindings.add(binding)
                position = self.positions.get(key)
                if position is None:
                    position = PositionOptions(key, row_score, len(self.positions), layer=self.layer(row))
                    self.positions[key] = position
                position.alternatives.append(row)
                position.layout_tie_pruned = False
                position.alternative_scores.append(row_score)
                position.binding_keys.append(binding)
                if self.collection_diagnostics:
                    self.collection_diagnostics.emit('position_ready',candidate_id=bound.candidate_id,
                        position_key=key,score=row_score,order=position.order,layer=position.layer,
                        binding_key=binding,alternative_count=len(position.alternatives))
                self.admitted_count += 1
                # An exhausted position cannot acquire a new time allowance by
                # being proposed again. New bindings remain diagnostic evidence.
                if not self.resumable and position.first_spent_s>=20. and position.retry_spent_s>=40.:
                    self.trace.append(('position_budget_already_spent',key,bound.candidate_id))
                    continue
                batch[key] = position
        finally:
            if self.schedule is not None: self.schedule.generation_deadline = self.deadline
        self.batch_count += 1
        self.prune_pending_ties()
        for position in batch.values():
            # Keep list indices stable: existing motion cursors refer to them.
            # Only the dispatch order changes when another binding arrives.
            alternatives = [PositionOptions((index,), score, index, alternatives=[row])
                            for index, (row, score) in enumerate(zip(
                                position.alternatives, position.alternative_scores))]
            ranked = layout_order(alternatives, adjacent_regions=self.adjacent_regions,
                                  area_tolerance_cells=self.area_tolerance_cells)
            position.alternative_order = tuple(option.order for option in ranked)
            position.score = ranked[0].score
        ordered = layout_order(batch.values(), adjacent_regions=self.adjacent_regions,
                               area_tolerance_cells=self.area_tolerance_cells)
        diagnostics = self.collection_diagnostics
        capture = diagnostics is not None and diagnostics.enabled
        decision = None
        if ordered and self.position_ranker is not None:
            try:
                window = ranking_window(self, ordered)
                if capture:
                    decision = diagnostics.decision(self, ordered, window)
                ordered = policy_order(window, ordered, self.position_ranker,
                    stopped=lambda: self.cancelled() or self.clock() >= self.deadline)
            except Exception as error:
                self.ranking_error = str(error) or type(error).__name__
                if capture:
                    diagnostics.emit('decision_failure', batch_index=self.batch_count, reason=self.ranking_error)
                raise PositionRankingError(self.ranking_error) from error
        elif capture:
            decision = diagnostics.decision(self, ordered)
        # Screen the bounded raw pool before selecting its best eight. Stopping
        # at eight admissions biases the batch toward producer visitation order.
        # Keep lower-ranked positions: a finite batch is not a rejection scope.
        ranked = ordered
        select = getattr(self.schedule, "select_positions", None)
        if select is not None:
            ordered = select(ordered, exhausted=self.exhausted)
        eligible = ordered
        ordered = eligible[:self.batch_size]
        if decision is not None:
            diagnostics.dispatch(decision, ranked, eligible, ordered)
        for position in ordered:
            self.pending.pop(position.key)
        append_snapshot(self.trace, ('position_batch' ,self.batch_count,dict(raw=raw,
            positions=len(ordered),total_raw=self.raw_count,total_positions=len(self.positions),
            elapsed_s=self.clock()-began,done=self.done,pending_positions=len(self.pending),
            ordered=[dict(key=p.key,score=p.score,order=p.order,layer=p.layer,bindings=len(p.alternatives)) for p in ordered])))
        return ordered

    def close(self):
        close=getattr(self.rows,'close',None)
        if close is not None: close()
