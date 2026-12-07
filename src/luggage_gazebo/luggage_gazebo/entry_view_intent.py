"""Rank untried entry intents; predicted gain is never coverage evidence."""
import numpy as np

from luggage_gazebo.entry_survey import NoRemainingEntryView
from luggage_gazebo.startup_joint_target import named_positions
from luggage_planning.geometry.observation_intents import entry_intent_pool, refine
from luggage_planning.geometry.observation_view_inputs import ObservationViewInputs


def select_entry_intent(*, launch, context, scene, model, intrinsics,
                        joint_names, measured, baseline, deadline, clock, record):
    def check():
        if clock() >= deadline:
            raise TimeoutError('ENTRY_SURVEY_INTENT_DEADLINE')

    check()
    if context.snapshot is None:
        if context.tried:
            raise NoRemainingEntryView('ENTRY_SURVEY_NO_OBSERVED_SNAPSHOT')
        context.selected = 'baseline'
        hint, diagnostics = refine(model, joint_names, measured, baseline)
        check()
        detail = dict(selected='baseline', reason='no_initial_snapshot', prediction_only=True)
        record(detail)
        return baseline, hint, diagnostics, detail

    enabled_sensors = launch['observer_inputs']['integrated_sensors']
    inputs = ObservationViewInputs(launch, context, scene, model, intrinsics, check,
        enabled_sensors=enabled_sensors, sample_remaining_unknown=True)
    measured_values = np.array(named_positions(measured, joint_names))
    pool = (entry_intent_pool(baseline, inputs.corners, inputs.axes, include_inverted_roll=True)
            if 'lidar' in enabled_sensors
            else entry_intent_pool(baseline, inputs.corners, inputs.axes))
    box_check = getattr(inputs, 'scene_box_collision', None)
    choices, rows = [], []
    for index, (name, pose) in enumerate(pool):
        if name in context.tried:
            continue
        check()
        hint, diagnostics = refine(model, joint_names, measured, pose)
        # A missing local hint does not establish unreachable. Native IK still
        # gets one opportunity, ranked after equally promising refined targets.
        collision = box_check(hint) if (hint is not None and box_check is not None) else None
        bound = int(inputs.visibility(hint, include_robot_occlusion=False).sum()) if hint is not None else 0
        travel = float(np.abs(np.array(hint)-measured_values).sum()) if hint is not None else None
        rows.append(dict(name=name, predicted_gain_upper_bound=bound, predicted_gain=None,
                         joint_travel_l1_rad=travel, scene_box_collision=collision,
                         refinement=diagnostics))
        choices.append((collision is not None, -bound, travel if travel is not None else float('inf'),
                        index, name, pose, hint, diagnostics, rows[-1]))
        check()
    if not choices:
        raise NoRemainingEntryView('ENTRY_SURVEY_VIEW_POOL_EXHAUSTED')
    record(dict(stage='coarse_ranked', candidates=rows, inputs=inputs.record, prediction_only=True))
    best_key, best = None, None
    for choice in sorted(choices, key=lambda row: row[:4]):
        if best_key is not None and choice[:4] >= best_key:
            break
        check()
        collides, _, travel, index, name, pose, hint, diagnostics, row = choice
        gain = int(inputs.visibility(hint).sum()) if hint is not None else 0
        row['predicted_gain'] = gain
        key = (collides, -gain, travel, index)
        if best_key is None or key < best_key:
            best_key, best = key, choice
        record(dict(stage='scored_candidate', candidate=dict(row), prediction_only=True))
        check()
    _, _, _, _, name, pose, hint, diagnostics, _ = best
    context.selected = name
    detail = dict(selected=name, candidates=rows, inputs=inputs.record, prediction_only=True)
    record(detail)
    return pose, hint, diagnostics, detail
