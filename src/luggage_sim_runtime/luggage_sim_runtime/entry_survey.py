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
import numpy as np

from luggage_mapping.entry_coverage import evaluate_entry_coverage


@dataclass(frozen=True)
class EntrySurveySettings:
    schema: str = 'uld_entry_survey_v1'
    max_views: int = 4
    total_budget_s: float = 600.
    return_reserve_s: float = 120.
    view_budget_s: float = 120.
    strict_per_view_evidence: bool = False
    prefer_surface_views: bool = False
    min_grazing_deg: float = 0.
    lidar_sweep_views: tuple = ()

    @classmethod
    def from_record(cls, record):
        if set(record) - set(cls.__dataclass_fields__) or set(cls.__dataclass_fields__) - set(record) - {
                'strict_per_view_evidence', 'prefer_surface_views', 'min_grazing_deg', 'lidar_sweep_views'}:
            raise ValueError('ENTRY_SURVEY_CONFIG_FIELDS')
        views = record.get('lidar_sweep_views', ())
        if (not isinstance(views, (tuple, list)) or len(views) > 12
                or any(not isinstance(v, (tuple, list)) or len(v) != 3
                       or not all(type(x) in (int, float) and math.isfinite(x) for x in v)
                       or not (0 < v[0] <= 1 and abs(v[1]) <= .5 and 0 < v[2] <= .5)
                       for v in views)):
            raise ValueError('ENTRY_SURVEY_LIDAR_SWEEP_FIELDS')
        result = cls(**{**record, 'lidar_sweep_views': tuple(map(tuple, views))})
        if views and (not result.strict_per_view_evidence or result.max_views != 1):
            raise ValueError('ENTRY_SURVEY_LIDAR_SWEEP_REQUIRES_ONE_STRICT_VIEW')
        if (result.schema not in ('uld_entry_survey_v1', 'uld_entry_survey_v2') or type(result.max_views) is not int
                or not 1 <= result.max_views <= 4):
            raise ValueError('ENTRY_SURVEY_CONFIG_VIEWS')
        times = (result.total_budget_s, result.return_reserve_s, result.view_budget_s)
        if any(type(v) not in (float, int) or not math.isfinite(v) or v <= 0 for v in times):
            raise ValueError('ENTRY_SURVEY_CONFIG_TIME')
        if (result.total_budget_s > 600 or result.return_reserve_s < 120
                or result.return_reserve_s >= result.total_budget_s or result.view_budget_s > 120):
            raise ValueError('ENTRY_SURVEY_CONFIG_BOUNDS')
        if (type(result.strict_per_view_evidence) is not bool
                or result.strict_per_view_evidence and result.schema != 'uld_entry_survey_v2'):
            raise ValueError('ENTRY_SURVEY_CONFIG_STRICT_EVIDENCE')
        if (type(result.min_grazing_deg) not in (int, float)
                or not 0 <= result.min_grazing_deg < 90
                or result.min_grazing_deg and not result.strict_per_view_evidence):
            raise ValueError('ENTRY_SURVEY_CONFIG_GRAZING')
        if (type(result.prefer_surface_views) is not bool
                or result.prefer_surface_views and (result.schema != 'uld_entry_survey_v2'
                                                    or not result.strict_per_view_evidence)):
            raise ValueError('ENTRY_SURVEY_CONFIG_SURFACE_VIEWS')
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
    arrival_stamp_ns: int | None = None
    target_keys: tuple | None = None
    surface_roi_count: int = 0
    prefer_surface_views: bool = False
    min_grazing_deg: float = 0.
    lidar_sweep_views: tuple = ()


@dataclass(frozen=True)
class EntryViewEvidence:
    snapshot: object
    receipt: object


def require_fresh_view_evidence(before, evidence, arrival_stamp_ns, expected_epoch):
    after, receipt = evidence.snapshot, evidence.receipt
    source = after.source
    previous_revision = 0 if before is None else before.source.observed_revision
    previous_stamp_ns = 0 if before is None else before.source.last_integrated_stamp_ns
    previous_map_revision = 0 if before is None else before.source.map_revision
    if (type(arrival_stamp_ns) is not int or arrival_stamp_ns <= 0
            or source.epoch != str(expected_epoch)
            or before is not None and source.epoch != before.source.epoch
            or source.observed_revision <= previous_revision
            or source.last_integrated_stamp_ns <= previous_stamp_ns
            or receipt.status != 'INTEGRATED'
            or receipt.identity.epoch != int(source.epoch)
            or receipt.identity.observed_revision != source.observed_revision
            or receipt.identity.map_revision < previous_map_revision
            or receipt.identity.map_revision > source.map_revision
            or receipt.identity.last_integrated_stamp_ns != source.last_integrated_stamp_ns
            or receipt.identity.geometry_hash != source.geometry_hash
            or receipt.identity.config_digest != source.config_digest
            or receipt.identity.clock_domain != source.clock_domain
            or receipt.identity.initialization_id != source.initialization_id
            or receipt.identity.declared_by != source.declared_by
            or receipt.identity.initialization_stamp_ns != source.initialization_stamp_ns
            or receipt.identity.verified_empty_sha256 != source.verified_empty_sha256
            or not receipt.sensor_id or not receipt.observation_id
            or type(receipt.input_stamp_ns) is not int
            or receipt.input_stamp_ns <= arrival_stamp_ns
            or receipt.input_stamp_ns > source.last_integrated_stamp_ns):
        raise RuntimeError('ENTRY_SURVEY_VIEW_EVIDENCE_NOT_FRESH')
    return dict(arrival_stamp_ns=arrival_stamp_ns, receipt_status=receipt.status,
                sensor_id=receipt.sensor_id,
                observation_id=receipt.observation_id, input_stamp_ns=receipt.input_stamp_ns,
                epoch=source.epoch, scene_revision=source.scene_revision,
                geometry_hash=source.geometry_hash, config_digest=source.config_digest,
                validity_generation=source.validity_generation,
                before_observed_revision=previous_revision,
                before_last_integrated_stamp_ns=previous_stamp_ns,
                observed_revision=source.observed_revision,
                map_revision=source.map_revision,
                receipt_map_revision=receipt.identity.map_revision,
                last_integrated_stamp_ns=source.last_integrated_stamp_ns,
                content_sha256=source.content_sha256)


class NoRemainingEntryView(RuntimeError):
    pass


class ObservationPlanInvalid(RuntimeError):
    """MoveGroup rejected the plan before dispatching any trajectory point."""


def survey_identity(snapshot):
    source, volume = snapshot.source, snapshot.volume
    return (source.producer, source.epoch, source.scene_revision, source.geometry_hash,
            source.config_digest, source.validity_generation, volume.origin_container,
            volume.resolution_m, volume.dimensions_xyz, volume.active)


def surface_unknown_roi(snapshot, maximum_targets=1200):
    """Unknown active cells above nearby sensor occupied columns, in native keys.

    Grid indices alone define the adjacency. No cargo height, shape or pose is
    inferred, and the complete volume remains the coverage and motion source.
    """
    volume = snapshot.volume
    nx, ny, nz = volume.dimensions_xyz
    shape = (nz, ny, nx)
    states = np.frombuffer(volume.states, dtype=np.uint8).reshape(shape)
    sources = np.frombuffer(volume.evidence_sources, dtype=np.uint8).reshape(shape)
    active = np.asarray(volume.active, dtype=bool).reshape(shape)
    elevated_occupied = (states == 2) & (sources == 1) & active
    elevated_occupied[0] = False
    highest = np.max(np.where(elevated_occupied, np.arange(nz)[:, None, None], -1), axis=0)
    nearby_highest = highest.copy()
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            dst_y = slice(max(0, dy), ny+min(0, dy))
            dst_x = slice(max(0, dx), nx+min(0, dx))
            src_y = slice(max(0, -dy), ny-max(0, dy))
            src_x = slice(max(0, -dx), nx-max(0, dx))
            np.maximum(nearby_highest[dst_y, dst_x], highest[src_y, src_x],
                       out=nearby_highest[dst_y, dst_x])
    roi = ((states == 0) & active & (np.arange(nz)[:, None, None] >= nearby_highest)
           & (nearby_highest > 0))
    flat = np.flatnonzero(roi)
    step = max(1, int(np.ceil(len(flat)/maximum_targets)))
    sampled = flat[::step]
    keys = tuple((int(key % nx), int((key//nx) % ny), int(key//(nx*ny))) for key in sampled)
    return keys, len(flat), int(np.count_nonzero(elevated_occupied))


def run_entry_survey(ports, settings, *, clock=time.monotonic):
    """One shared deadline; ports own capture, guarded motion and owner authority.

    A successful return and fresh final coverage are mandatory even if coverage
    was complete before motion. Any uncertain action failure propagates; only
    an explicit IK refusal, or a terminal plan rejection with proven-empty
    execution (both before any motion), may advance to another intent.
    The caller invokes Prepare only after this function returns successfully.
    """
    began = clock()
    deadline = began + settings.total_budget_s
    survey_deadline = deadline - settings.return_reserve_s
    tried = set()
    identity = None
    last_source = None
    coverage = None

    def capture(limit, stage, supplied=None):
        nonlocal identity, last_source, coverage
        if clock() >= limit:
            raise TimeoutError('ENTRY_SURVEY_DEADLINE')
        snapshot = ports.capture(limit) if supplied is None else supplied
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
            context = EntryViewContext(ports.epoch, snapshot, frozenset(tried),
                                       min_grazing_deg=settings.min_grazing_deg if not attempt else 0.,
                                       lidar_sweep_views=settings.lidar_sweep_views)
            if settings.prefer_surface_views and attempt and snapshot is not None:
                keys, count, occupied_count = surface_unknown_roi(snapshot)
                context.target_keys = keys if keys else None
                context.surface_roi_count = count
                context.prefer_surface_views = bool(keys)
                ports.record(dict(stage='surface_roi', attempt=attempt+1,
                                  unknown_near_observed_surface=count,
                                  sampled_targets=len(keys),
                                  elevated_sensor_occupied=occupied_count,
                                  prediction_only=True))
            before = set(coverage.unknown_keys) if coverage is not None else None
            attempt_deadline = min(survey_deadline, clock()+settings.view_budget_s)
            attempt_began = clock()
            result = 'observed'
            try:
                ports.observe(context, attempt_deadline)
            except NoRemainingEntryView:
                break
            except RuntimeError as exc:
                # Both named boundaries precede any executed motion: IK refusal
                # precedes dispatch, ObservationPlanInvalid proves zero executed
                # trajectory points. Transport timeouts, partial execution and
                # MoveGroup failures beyond that class do not enter here.
                if not (str(exc).startswith('INITIAL_OBSERVATION_IK_REFUSED:')
                        or isinstance(exc, ObservationPlanInvalid)):
                    raise
                result = str(exc)
            if context.selected is None or context.selected in tried:
                raise RuntimeError('ENTRY_SURVEY_VIEW_IDENTITY_INVALID')
            tried.add(context.selected)
            join = None
            if settings.strict_per_view_evidence and result == 'observed':
                evidence = ports.capture_integrated_view(context, attempt_deadline)
                join = require_fresh_view_evidence(context.snapshot, evidence,
                    context.arrival_stamp_ns, context.epoch)
                snapshot = capture(attempt_deadline, 'after_view', evidence.snapshot)
            else:
                snapshot = capture(survey_deadline, 'after_view')
            gain = (len(before-set(coverage.unknown_keys))
                    if before is not None and coverage is not None else None)
            ports.record(dict(stage='view_result', attempt=attempt+1, view=context.selected,
                result=result, elapsed_s=clock()-attempt_began, actual_newly_confirmed=gain,
                remaining_s=max(0., survey_deadline-clock()), integration=join))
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
