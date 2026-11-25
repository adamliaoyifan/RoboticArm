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

    inputs = ObservationViewInputs(launch, context, scene, model, intrinsics, check,
        enabled_sensors=launch['observer_inputs']['integrated_sensors'], sample_remaining_unknown=True)
    measured_values = np.array(named_positions(measured, joint_names))
    choices, rows = [], []
    for index, (name, pose) in enumerate(entry_intent_pool(baseline, inputs.corners, inputs.axes)):
        if name in context.tried:
            continue
        check()
        hint, diagnostics = refine(model, joint_names, measured, pose)
        # A missing local hint does not establish unreachable. Native IK still
        # gets one opportunity, ranked after equally promising refined targets.
        gain = int(inputs.visibility(hint).sum()) if hint is not None else 0
        travel = float(np.abs(np.array(hint)-measured_values).sum()) if hint is not None else None
        rows.append(dict(name=name, predicted_gain=gain, joint_travel_l1_rad=travel,
                         refinement=diagnostics))
        choices.append((-gain, travel if travel is not None else float('inf'), index,
                        name, pose, hint, diagnostics))
        check()
    if not choices:
        raise NoRemainingEntryView('ENTRY_SURVEY_VIEW_POOL_EXHAUSTED')
    _, _, _, name, pose, hint, diagnostics = min(choices, key=lambda row: row[:3])
    context.selected = name
    detail = dict(selected=name, candidates=rows, inputs=inputs.record, prediction_only=True)
    record(detail)
    return pose, hint, diagnostics, detail
