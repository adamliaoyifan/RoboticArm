"""One immutable position view. Only the batch source owns live bindings and cursors."""
from dataclasses import dataclass

from .admission_replay import digest
from .certified_layout import CertifiedLayoutSelection
from .search_keys import input_key


class PositionRankingError(RuntimeError):
    """The policy could not return an authorized order before the search stopped."""


@dataclass(frozen=True, slots=True)
class PositionObservation:
    geometry_hash: str = ''
    snapshot_id: str = ''
    map_revision: int = 0
    observation_id: str = ''
    observation_stamp_ns: int = 0
    generation: int = 0
    box_wdh: tuple = ()
    domain_sha256: str = ''
    admission_snapshot_sha256: str = ''
    search_mode: str = ''
    placement_policy: str = ''
    configuration_id: str = ''


@dataclass(frozen=True, slots=True)
class RankedPosition:
    position_id: str
    key: tuple
    score: tuple
    order: int
    layer: str
    candidate_ids: tuple

    @property
    def ranking_id(self):
        return self.candidate_ids[0]


@dataclass(frozen=True, slots=True)
class RankingBudget:
    batch_size: int
    visit_items: int
    visit_s: float
    adjacent_regions: bool
    area_tolerance_cells: int
    limits: tuple
    used: tuple
    layer_used: tuple
    reserve_released: bool
    upper_present: bool
    floor_deadline_s: float


@dataclass(frozen=True, slots=True)
class PositionRankingWindow:
    """Immutable rows in native order. The key uses container-absolute XYZ."""
    decision_schema = 'position-decision-v1'

    request_id: str
    batch_index: int
    deadline_s: float
    observation: PositionObservation
    positions: tuple[RankedPosition, ...]
    budget: RankingBudget
    raw_count: int
    exhausted: bool

    @property
    def native_order(self):
        return tuple(row.position_id for row in self.positions)

    @property
    def window_sha256(self):
        return input_key('position-ranking-window-v1', self)


@dataclass(frozen=True, slots=True)
class CursorBoundRankingWindow(PositionRankingWindow):
    """Live searches commit to the pending cursor state without exposing motion work."""
    decision_schema = 'position-decision-v2'
    cursor_sha256: str

    @property
    def window_sha256(self):
        return input_key('position-ranking-window-v2', self)


def cursor_records(source, positions):
    by_key = {row.key: row.position_id for row in positions}
    return [dict(position_id=by_key[p.key], first_spent_s=p.first_spent_s,
                 retry_spent_s=p.retry_spent_s, restarted_indices=sorted(p.restarted_indices),
                 work=[dict(candidate_id=c.candidate.candidate_id, progress=c.progress,
                            finished=c.finished) for c in p.cursors])
            for p in source.pending.values()]


def ranking_window(source, ordered):
    """Snapshot scalar inputs on demand. Never pass live search state to a ranker."""
    schedule = source.schedule
    budget = RankingBudget(
        source.batch_size, source.visit_items, source.visit_s,
        source.adjacent_regions, source.area_tolerance_cells,
        tuple(getattr(schedule, 'limits', {}).items()),
        tuple(getattr(schedule, 'used', {}).items()),
        tuple((layer, tuple(used.items()))
              for layer, used in getattr(schedule, 'layer_used', {}).items()),
        getattr(schedule, 'reserve_released', False),
        getattr(schedule, 'upper_present', False),
        getattr(schedule, 'floor_deadline', source.deadline))
    positions = tuple(RankedPosition(
        input_key('placement-position-v1', p.key), p.key, p.score, p.order, p.layer,
        tuple(p.alternatives[i][0].candidate_id for i in p.alternative_order),
    ) for p in ordered)
    return CursorBoundRankingWindow(source.request_id, source.batch_count, source.deadline,
                                    source.observation(), positions, budget,
                                    source.raw_count, source.exhausted,
                                    digest(cursor_records(source, positions)))


def policy_order(window, native, ranker, *, stopped):
    """Resolve a total permutation before layer admission. Fail without partial dispatch."""
    if stopped():
        raise PositionRankingError('CANCELLED_OR_DEADLINE')
    ids = tuple(ranker(window))
    if stopped():
        raise PositionRankingError('CANCELLED_OR_DEADLINE')
    lookup = dict(zip(window.native_order, native))
    if (len(ids) != len(native) or any(type(value) is not str for value in ids)
            or len(set(ids)) != len(native) or set(ids) != lookup.keys()):
        raise PositionRankingError('INVALID_POSITION_PERMUTATION')
    return tuple(lookup[value] for value in ids)


def layout_order(positions, *, adjacent_regions, area_tolerance_cells):
    """Apply the existing finite-set selector repeatedly, with zero motion cost.

    Motion is unknown here. It cannot outrank layout. Stable candidate identity is
    the last tie break when all original geometric comparison fields agree.
    """
    remaining, result = list(positions), []
    while remaining:
        if adjacent_regions:
            selector = CertifiedLayoutSelection(area_tolerance_cells=area_tolerance_cells)
            for position in remaining:
                _, selected = selector.retain((*position.score, 0, position.ranking_id), position)
        else:
            selected = min(remaining, key=lambda row: (row.score, row.ranking_id, row.order))
        result.append(selected)
        remaining.remove(selected)
    return tuple(result)
