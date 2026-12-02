"""ROI-focused view ranking using the existing bounded opening-eye pool.

Predicted visibility ranks one intent only. The caller still performs collision
aware IK and a full-arm guarded route; no fallback or extra native attempt.
"""
import numpy as np
from luggage_planning.geometry.observation_view_inputs import ObservationViewInputs
from luggage_planning.geometry.observation_intents import intent_pool, refine
from luggage_planning.geometry.container_aim_utils import look_at_quaternion


def select_container_intent(*, launch, context, scene, model, intrinsics,
                            joint_names, measured, baseline, deadline, clock, record):
    def check():
        if clock() >= deadline:
            raise TimeoutError('CONTAINER_VIEW_INTENT_DEADLINE')
    inputs = ObservationViewInputs(launch, context, scene, model, intrinsics, check)
    check()
    if not len(inputs.targets):
        raise RuntimeError('CONTAINER_VIEW_NO_UNKNOWN_TARGET')
    aim = inputs.targets.mean(axis=0)
    rows, choices = [], []
    measured_values = np.array([dict(zip(measured.name, measured.position))[name] for name in joint_names])
    for name, pose in intent_pool(baseline, inputs.corners, inputs.axes):
        check()
        eye = pose.pose.position
        quat = look_at_quaternion([eye.x, eye.y, eye.z], aim, up=inputs.axes[2].tolist())
        (pose.pose.orientation.x, pose.pose.orientation.y,
         pose.pose.orientation.z, pose.pose.orientation.w) = map(float, quat)
        hint, detail = refine(model, joint_names, measured, pose)
        count = int(inputs.visibility(hint).sum()) if hint is not None else 0
        travel = float(np.abs(np.asarray(hint)-measured_values).sum()) if hint is not None else None
        rows.append(dict(case=name, predicted_roi_keys=count, joint_travel_l1_rad=travel, refinement=detail))
        if count:
            choices.append((-count, travel, len(rows)-1, pose, hint, detail))
    check()
    if not choices:
        record(dict(status='no_predicted_roi_gain', candidates=rows, inputs=inputs.record))
        raise RuntimeError('CONTAINER_VIEW_NO_PREDICTED_GAIN')
    _, _, index, pose, hint, detail = min(choices, key=lambda item:item[:3])
    result = dict(status='selected', selected=rows[index]['case'], candidates=rows,
                  inputs=inputs.record, observation_is_admission=False)
    record(result)
    return pose, hint, detail, result
