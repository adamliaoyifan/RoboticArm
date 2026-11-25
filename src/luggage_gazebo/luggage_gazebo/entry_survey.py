"""Once-per-empty-ULD survey policy, independent of ROS and packing search.

Coverage counts the complete owner volume. Visibility predictions only order
the bounded outside-aperture proposals. This module never writes free space
or authorizes a carry route. V1 requires complete coverage; V2 permits planning
on a measured partial map, with unknown still blocked by the motion consumers.
"""
from dataclasses import dataclass
import json
import math
from pathlib import Path
import time

from luggage_mapping.entry_coverage import evaluate_entry_coverage


@dataclass(frozen=True)
class EntrySurveySettings:
    schema: str = 'uld_entry_survey_v1'
    max_views: int = 4
    total_budget_s: float = 600.
    return_reserve_s: float = 120.
    view_budget_s: float = 120.

    @classmethod
    def from_record(cls, record):
        if set(record) != set(cls.__dataclass_fields__):
            raise ValueError('ENTRY_SURVEY_CONFIG_FIELDS')
        result = cls(**record)
        if (result.schema not in ('uld_entry_survey_v1', 'uld_entry_survey_v2') or type(result.max_views) is not int
                or not 1 <= result.max_views <= 4):
            raise ValueError('ENTRY_SURVEY_CONFIG_VIEWS')
        times = (result.total_budget_s, result.return_reserve_s, result.view_budget_s)
        if any(type(v) not in (float, int) or not math.isfinite(v) or v <= 0 for v in times):
            raise ValueError('ENTRY_SURVEY_CONFIG_TIME')
        if (result.total_budget_s > 600 or result.return_reserve_s < 120
                or result.return_reserve_s >= result.total_budget_s or result.view_budget_s > 120):
            raise ValueError('ENTRY_SURVEY_CONFIG_BOUNDS')
        return result

    @classmethod
    def load(cls, path):
        return cls.from_record(json.loads(Path(path).read_bytes()))


@dataclass
class EntryViewContext:
    """One attempt's explicit state; selection is recorded before its native RPC."""
    epoch: int
    snapshot: object
    tried: frozenset
    selected: str | None = None


class NoRemainingEntryView(RuntimeError):
    pass


def survey_identity(snapshot):
    source, volume = snapshot.source, snapshot.volume
    return (source.producer, source.epoch, source.scene_revision, source.geometry_hash,
            source.config_digest, source.validity_generation, volume.origin_container,
            volume.resolution_m, volume.dimensions_xyz, volume.active)


def run_entry_survey(ports, settings, *, clock=time.monotonic):
    """One shared deadline; ports own capture, guarded motion and owner authority.

    A successful return and fresh final coverage are mandatory even if coverage
    was complete before motion. Any uncertain action failure propagates; only
    an explicit IK refusal (before any motion) may advance to another intent.
    The caller invokes Prepare only after this function returns successfully.
    """
    began = clock()
    deadline = began + settings.total_budget_s
    survey_deadline = deadline - settings.return_reserve_s
    tried = set()
    identity = None
    last_source = None
    coverage = None

    def capture(limit, stage):
        nonlocal identity, last_source, coverage
        if clock() >= limit:
            raise TimeoutError('ENTRY_SURVEY_DEADLINE')
        snapshot = ports.capture(limit)
        if clock() >= limit:
            raise TimeoutError('ENTRY_SURVEY_DEADLINE')
        if snapshot is None:
            if identity is not None:
                raise RuntimeError('ENTRY_SURVEY_OWNER_LOST')
            return None
        current = survey_identity(snapshot)
        if identity is not None and current != identity:
            raise RuntimeError('ENTRY_SURVEY_IDENTITY_CHANGED')
        identity = current
        source = snapshot.source
        if last_source is not None and (source.observed_revision < last_source.observed_revision
                or source.last_integrated_stamp_ns < last_source.last_integrated_stamp_ns
                or source.map_revision < last_source.map_revision):
            raise RuntimeError('ENTRY_SURVEY_EVIDENCE_ROLLBACK')
        last_source = source
        coverage = evaluate_entry_coverage(snapshot)
        ports.record(dict(stage=stage, elapsed_s=clock()-began, coverage=coverage.record()))
        return snapshot

    try:
        ports.begin(survey_deadline)
        snapshot = capture(survey_deadline, 'initial')
        for attempt in range(settings.max_views):
            if coverage is not None and coverage.complete:
                break
            if clock() >= survey_deadline:
                break
            context = EntryViewContext(ports.epoch, snapshot, frozenset(tried))
            before = set(coverage.unknown_keys) if coverage is not None else None
            attempt_deadline = min(survey_deadline, clock()+settings.view_budget_s)
            attempt_began = clock()
            result = 'observed'
            try:
                ports.observe(context, attempt_deadline)
            except NoRemainingEntryView:
                break
            except RuntimeError as exc:
                # This named boundary precedes dispatch of the MoveGroup action.
                # Transport timeouts and MoveGroup failures do not enter here.
                if not str(exc).startswith('INITIAL_OBSERVATION_IK_REFUSED:'):
                    raise
                result = str(exc)
            if context.selected is None or context.selected in tried:
                raise RuntimeError('ENTRY_SURVEY_VIEW_IDENTITY_INVALID')
            tried.add(context.selected)
            snapshot = capture(survey_deadline, 'after_view')
            gain = (len(before-set(coverage.unknown_keys))
                    if before is not None and coverage is not None else None)
            ports.record(dict(stage='view_result', attempt=attempt+1, view=context.selected,
                result=result, elapsed_s=clock()-attempt_began, actual_newly_confirmed=gain,
                remaining_s=max(0., survey_deadline-clock())))
        # Return once, never between views. An exhausted survey does not spend
        # its cleanup reserve on an additional candidate.
        if clock() >= deadline:
            raise TimeoutError('ENTRY_SURVEY_DEADLINE')
        ports.return_to_pick(deadline)
        snapshot = capture(deadline, 'final')
        if snapshot is None or coverage is None:
            raise RuntimeError('ENTRY_SURVEY_INCOMPLETE')
        if settings.schema == 'uld_entry_survey_v1':
            if not coverage.complete:
                raise RuntimeError('ENTRY_SURVEY_INCOMPLETE')
        elif dict(coverage.source_counts)['sensor'] == 0:
            # An integrated frame alone may contain no in-domain rays. Never
            # substitute predicted visibility or a declared-empty prior here.
            raise RuntimeError('ENTRY_SURVEY_NO_OBSERVED_CELLS')
        ports.record(dict(stage='complete', elapsed_s=clock()-began,
                          tried=sorted(tried), survey_completed=True,
                          policy=settings.schema, coverage=coverage.record(), motion_permission=False))
        return snapshot
    except Exception as exc:
        ports.record(dict(stage='failed', reason=type(exc).__name__+':'+str(exc),
                          tried=sorted(tried), elapsed_s=clock()-began))
        raise
