"""Bounded startup intent selection; a proposal, never a second planner.

The measured pre-view snapshot ranks at most four input-derived intents. The
caller still makes exactly one collision-aware native IK request and one
guarded observation action. Failed native admission cannot retry another view.
"""
import copy
import time

import numpy as np

from luggage_sim_runtime.startup_joint_target import named_positions
from luggage_sim_runtime.startup_view_inputs import StartupViewInputs, UnsupportedPrediction


def adaptive_reason(launch, policy, context):
    if policy not in ('observed-only', 'verified-empty'):
        return 'not_observed_only'
    sensors = set(launch.get('observer_inputs', {}).get('integrated_sensors', []))
    if sensors not in ({'lidar'}, {'rgbd', 'lidar'}):
        return 'not_explicit_lidar_or_rgbd_lidar'
    if context is None or context.snapshot is None:
        return 'no_complete_pre_view_snapshot'
    return None


from luggage_planning.geometry.observation_intents import intent_pool, refine


def paired_choice(rows, floor):
    """Count improvement, not set dominance; preserve exact losses in records."""
    baseline = np.array(rows[0]['visibility'], dtype=bool)
    base_floor, base_volume = int(baseline[floor].sum()), int(baseline.sum())
    qualified = []
    for index, row in enumerate(rows):
        if row.get('visibility') is None:
            row['qualified'] = False
            continue
        mask = np.array(row['visibility'], dtype=bool)
        row.update(floor=int(mask[floor].sum()), volume=int(mask.sum()),
            gained=int((mask & ~baseline).sum()), lost=int((baseline & ~mask).sum()),
            gained_floor=int((mask & ~baseline & floor).sum()),
            lost_floor=int((baseline & ~mask & floor).sum()))
        row['qualified'] = row['floor'] > base_floor and row['volume'] >= base_volume
        if row['qualified']:
            qualified.append((index, row))
    if not qualified:
        return 0
    return min(qualified, key=lambda entry: (-entry[1]['floor'], -entry[1]['volume'],
                                            entry[1]['joint_travel_l1_rad'], entry[0]))[0]


def select_startup_intent(*, launch, policy, context, scene, model, intrinsics,
                          joint_names, measured, baseline, deadline, clock=time.monotonic,
                          record=lambda detail: None):
    """One shared deadline includes input loading, refinements and predictions.

    Unsupported optional models retain baseline with a reason. Corrupt source
    identities and false claimed IK solutions refuse; they are not fallbacks.
    Exhaustion refuses before a native call, never renews its time allowance.
    """
    detail = dict(status='evaluating', selected='baseline', candidates=[],
                  motion_authority=False, prediction_assumes_hint_branch=True,
                  actual_observation_gain='not_evaluated')

    def check_budget():
        if clock() >= deadline:
            detail['status'] = 'budget_exhausted'
            record(detail)
            raise RuntimeError('INITIAL_OBSERVATION_IK_BUDGET_EXHAUSTED')

    reason = adaptive_reason(launch, policy, context)
    inputs = None
    if reason is None:
        check_budget()
        try:
            enabled = tuple(launch.get('observer_inputs', {}).get('integrated_sensors', ('rgbd', 'lidar')))
            inputs = StartupViewInputs(launch, context, scene, model, intrinsics, check_budget,
                                       enabled_sensors=enabled)
        except UnsupportedPrediction as exc:
            reason = str(exc)
        else:
            detail['inputs'] = inputs.record
    detail['baseline_reason'] = reason
    check_budget()
    refined, refinement = refine(model, joint_names, measured, baseline)
    check_budget()
    if inputs is None or refined is None:
        detail.update(status='baseline', baseline_reason=reason or 'baseline_refinement_not_converged')
        record(detail)
        return baseline, refined, refinement, detail
    measured_values = np.array(named_positions(measured, joint_names))
    pool = intent_pool(baseline, inputs.corners, inputs.axes)
    hints = [(refined, refinement)]
    for index, (name, pose) in enumerate(pool):
        check_budget()
        if index:
            hints.append(refine(model, joint_names, measured, pose))
        hint, diagnostics = hints[index]
        row = dict(case=name, refinement=diagnostics, visibility=None)
        detail['candidates'].append(row)
        if hint is not None:
            mask = inputs.visibility(hint)
            row.update(visibility=mask.astype(int).tolist(),
                       joint_travel_l1_rad=float(np.abs(np.array(hint)-measured_values).sum()))
        check_budget()
    selected = paired_choice(detail['candidates'], inputs.floor)
    detail.update(status='selected' if selected else 'baseline', selected=pool[selected][0],
                  baseline_reason=None if selected else 'no_paired_improvement')
    record(detail)
    hint, diagnostics = hints[selected]
    return pool[selected][1], hint, diagnostics, detail
