"""Rank untried entry intents; predicted gain is never coverage evidence."""
import copy

import numpy as np

from luggage_sim_runtime.entry_survey import NoRemainingEntryView
from luggage_sim_runtime.startup_joint_target import named_positions
from luggage_planning.geometry.observation_intents import entry_intent_pool, refine
from luggage_planning.geometry.observation_view_inputs import ObservationViewInputs


SWEEP_PATH_FRACTIONS = (.25, .5, .75, 1.)


def sweep_proposals(baseline, corners, axes, views):
    """Generate outside optical poses from aperture-relative fractions."""
    from luggage_planning.geometry.container_aim_utils import look_at_quaternion

    center = corners.mean(axis=0)
    normal, lateral, up = axes
    width = np.ptp((corners-center) @ lateral)
    height = np.ptp((corners-center) @ up)
    # Pair the highest eye with the widest configured lateral offset at
    # that standoff. Keep the original proposals and the 12-view pool bound.
    if 1 < len(views) < 12:
        distance, _, elevation = max(views, key=lambda view: view[2])
        offset = max((y for d, y, _ in views if d == distance), key=abs)
        combined = (distance, offset, elevation)
        if combined not in views:
            views = (*views, combined)

    proposals = []
    for index, (distance, offset, elevation) in enumerate(views):
        eye = center + width*(distance*normal + offset*lateral) + height*elevation*up
        pose = copy.deepcopy(baseline)
        p, q = pose.pose.position, pose.pose.orientation
        p.x, p.y, p.z = map(float, eye)
        q.x, q.y, q.z, q.w = map(float, look_at_quaternion(eye, center, up=(-up).tolist()))
        proposals.append((f'lidar_sweep_{index}', pose))
    return proposals


def select_entry_intent(*, launch, context, scene, model, intrinsics,
                        joint_names, measured, baseline, deadline, clock, record):
    def check():
        if clock() >= deadline:
            raise TimeoutError('ENTRY_SURVEY_INTENT_DEADLINE')

    check()
    sweep = getattr(context, 'lidar_sweep_views', ())
    if sweep and (context.snapshot is None or
                  tuple(launch['observer_inputs']['integrated_sensors']) != ('lidar',)):
        raise ValueError('ENTRY_SURVEY_LIDAR_SWEEP_REQUIRES_LIDAR_SNAPSHOT')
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
    if sweep:
        from scipy.spatial.transform import Rotation
        from luggage_description.scene_tf_config_utils import load_scene_tf_config, world_transform
        from luggage_sim_runtime.lidar_sight import visible_through_occ

        config = load_scene_tf_config(launch['resolved']['scene_tf_config'])
        translation, rotation = world_transform(config, 'container_link')
        inverse = Rotation.from_euler('xyz', rotation).inv()
        pool = sweep_proposals(baseline, inputs.corners, inputs.axes, sweep)
    elif 'lidar' in enabled_sensors:
        pool = entry_intent_pool(baseline, inputs.corners, inputs.axes, include_inverted_roll=True)
    else:
        pool = entry_intent_pool(baseline, inputs.corners, inputs.axes)
    box_check = getattr(inputs, 'scene_box_collision', None)
    lidar_only = tuple(enabled_sensors) == ('lidar',)
    grazing = context.min_grazing_deg if lidar_only else 0.

    def predicted_visibility(hint, *, coarse=False, diagnostics=None):
        visible = (inputs.visibility(hint, include_robot_occlusion=False)
                   if coarse else inputs.visibility(hint))
        if grazing:
            eye = model.robot.tcp(hint, inputs.sensor_paths['lidar'])[:3, 3]
            delta = eye - inputs.targets
            downward = delta @ inputs.axes[2]
            visible = visible & (downward >= np.sin(np.deg2rad(grazing))*np.linalg.norm(delta, axis=1))
        if sweep and not coarse:
            eye_world = model.robot.tcp(hint, inputs.sensor_paths['lidar'])[:3, 3]
            eye_container = inverse.apply(eye_world - translation)
            clear = visible_through_occ(context.snapshot.volume, eye_container, inputs.keys)
            if diagnostics is not None:
                diagnostics['occluded_by_map'] = int(np.count_nonzero(visible & ~clear))
            visible = visible & clear
        return visible

    def predicted_gain(hint, *, coarse=False, diagnostics=None):
        if hint is None:
            return 0
        if not sweep:
            return int(predicted_visibility(hint, coarse=coarse).sum())
        union = np.zeros(len(inputs.keys), dtype=bool)
        for fraction in SWEEP_PATH_FRACTIONS:
            check()
            joints = measured_values + fraction * (np.asarray(hint) - measured_values)
            visible = predicted_visibility(joints, coarse=coarse,
                                           diagnostics=diagnostics if fraction == 1. else None)
            union |= visible
        gain = int(union.sum())
        if diagnostics is not None:
            diagnostics.update(endpoint_predicted_gain=int(visible.sum()),
                               path_only_predicted_gain=int(np.count_nonzero(union & ~visible)))
        return gain

    choices, rows = [], []
    for index, (name, pose) in enumerate(pool):
        if name in context.tried:
            continue
        check()
        hint, diagnostics = refine(model, joint_names, measured, pose)
        # A missing local hint does not establish unreachable. Native IK still
        # gets one opportunity, ranked after equally promising refined targets.
        collision = box_check(hint) if (hint is not None and box_check is not None) else None
        bound = predicted_gain(hint, coarse=True)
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
    if context.prefer_surface_views and context.tried and not sweep:
        center = inputs.corners.mean(axis=0)
        up = inputs.axes[2]
        lateral = inputs.axes[1]
        width = float(np.ptp((inputs.corners-center)@lateral))
        preferred = []
        for choice in choices:
            collides, neg_bound, travel, index, name, pose, hint, diagnostics, row = choice
            eye = np.array([pose.pose.position.x, pose.pose.position.y, pose.pose.position.z])
            offset = eye-center
            if (collides or hint is None or neg_bound >= 0 or offset@up <= 0
                    or abs(offset@lateral) >= width/8):
                continue
            check()
            visible = inputs.visibility(hint)
            downward = int(np.count_nonzero(visible & ((eye-inputs.targets)@up > 0)))
            gain = int(np.count_nonzero(visible))
            row['predicted_gain'] = gain
            row['roi_visible_downward'] = downward
            record(dict(stage='scored_candidate', candidate=dict(row), prediction_only=True))
            if downward:
                priority = (-gain, -downward) if lidar_only else (-downward, -gain)
                preferred.append(((*priority, travel, index), choice))
            check()
        if preferred:
            _, best = min(preferred, key=lambda item: item[0])
            name, pose, hint, diagnostics, row = best[4:]
            context.selected = name
            detail = dict(selected=name, candidates=rows, inputs=inputs.record,
                          surface_roi=dict(unknown_count=context.surface_roi_count,
                                           sampled_targets=len(context.target_keys),
                                           selected_visible_downward=row['roi_visible_downward']),
                          prediction_only=True)
            record(detail)
            return pose, hint, diagnostics, detail
    # Only fully scored views within the best collision class can compete.
    # Use a fixed band relative to the maximum, never to the last runner-up.
    min_gain_fraction = .98 if lidar_only else 1.
    best_gain = 0
    scored = []
    choices.sort(key=lambda row: row[:4])
    best_collision_class = choices[0][0]
    for choice in choices:
        if choice[0] != best_collision_class or -choice[1] < best_gain * min_gain_fraction:
            break
        check()
        collides, _, travel, index, name, pose, hint, diagnostics, row = choice
        gain = predicted_gain(hint, diagnostics=row)
        row['predicted_gain'] = gain
        best_gain = max(best_gain, gain)
        scored.append((travel, -gain, index, choice))
        record(dict(stage='scored_candidate', candidate=dict(row), prediction_only=True))
        check()
    minimum = best_gain * min_gain_fraction
    best = min(item for item in scored if -item[1] >= minimum)[-1]
    _, _, _, _, name, pose, hint, diagnostics, _ = best
    context.selected = name
    detail = dict(selected=name, candidates=rows, inputs=inputs.record, prediction_only=True)
    detail.update(min_grazing_deg=grazing, best_predicted_gain=best_gain, minimum_competing_gain=minimum)
    if sweep:
        detail['path_prediction'] = dict(model='joint_linear_union', fractions=list(SWEEP_PATH_FRACTIONS),
                                         measured_seed=measured_values.tolist(),
                                         joint_names=list(joint_names))
    if context.prefer_surface_views:
        detail['surface_roi'] = dict(unknown_count=context.surface_roi_count,
                                     sampled_targets=len(context.target_keys),
                                     selected_visible_downward=0, fallback='no_downward_central_view')
    record(detail)
    return pose, hint, diagnostics, detail
