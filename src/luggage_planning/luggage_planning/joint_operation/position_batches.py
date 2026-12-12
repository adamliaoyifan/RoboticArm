"""Bounded exact-position batches. Geometry admission is not motion validity."""
from dataclasses import dataclass, field, fields
from .position_ranking import (
    PositionObservation, PositionRankingError, layout_order, policy_order, ranking_window,
)
from luggage_planning.joint_operation.search_keys import input_key
from luggage_planning.joint_operation.orientations import horizontal_orientation


@dataclass
class PositionOptions:
    key: tuple
    score: tuple
    order: int
    alternatives: list = field(default_factory=list)
    cursors: list = field(default_factory=list)
    alternative_scores: list = field(default_factory=list)
    alternative_order: tuple = ()
    first_spent_s: float = 0.
    retry_spent_s: float = 0.
    restarted_indices: set = field(default_factory=set)
    layer: str = "floor"
    binding_keys: list = field(default_factory=list)

    @property
    def ranking_id(self):
        index = self.alternative_order[0] if self.alternative_order else 0
        return self.alternatives[index][0].candidate_id


def placement_position_key(pose, support_identity=()):
    """Exact settled centre and stable cuboid orientation, not grasp heading.

    Opposite horizontal headings can realize the same cuboid position. Their
    physical transforms remain distinct bound alternatives and checker inputs.
    No coordinate rounding or joint-path equivalence is introduced here.
    """
    return tuple(pose.translation), horizontal_orientation(pose).value, support_identity


class PositionBatchSource:
    def __init__(self, rows, *, key, score, screen, materialize, clock, deadline,
                 cancelled, trace, schedule=None, allowed=None, batch_size=8,
                 visit_items=64, visit_s=5., adjacent_regions=False, area_tolerance_cells=0,
                 layer=lambda row: "floor", resumable=False, position_ranker=None,
                 request_id='', observation=PositionObservation, observed_domain=None):
        self.observed_domain = observed_domain
        self.position_ranker = position_ranker
        self.request_id, self.observation = request_id, observation
        self.ranking_error = None
        self.resumable = resumable
        self.rows = iter(rows)
        self.layer = layer
        self.key, self.score, self.screen, self.materialize = key, score, screen, materialize
        self.clock, self.deadline, self.cancelled = clock, deadline, cancelled
        self.trace, self.schedule, self.allowed = trace, schedule, allowed
        self.batch_size, self.visit_items, self.visit_s = batch_size, visit_items, visit_s
        self.adjacent_regions, self.area_tolerance_cells = adjacent_regions, area_tolerance_cells
        self.positions, self.bindings = {}, set()
        self.exhausted = False
        self.pending = {}
        self.batch_count = self.raw_count = self.admitted_count = 0
        self.collection_diagnostics = None

    @property
    def done(self):
        return self.exhausted and not self.pending

    def next_batch(self):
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
                self.bindings.add(binding)
                row_score = tuple(self.score(row))
                position = self.positions.get(key)
                if position is None:
                    position = PositionOptions(key, row_score, len(self.positions), layer=self.layer(row))
                    self.positions[key] = position
                position.alternatives.append(row)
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
        self.trace.append(('position_batch' ,self.batch_count,dict(raw=raw,
            positions=len(ordered),total_raw=self.raw_count,total_positions=len(self.positions),
            elapsed_s=self.clock()-began,done=self.done,pending_positions=len(self.pending),
            ordered=[dict(key=p.key,score=p.score,order=p.order,layer=p.layer,bindings=len(p.alternatives)) for p in ordered])))
        return ordered

    def close(self):
        close=getattr(self.rows,'close',None)
        if close is not None: close()
