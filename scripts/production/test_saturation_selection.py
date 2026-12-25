from copy import deepcopy
from hashlib import sha256
import json

import pytest

from chain_controller import ControllerReplay
from luggage_planning.joint_operation.certification import _wire_leg
from luggage_planning.joint_operation.contracts import JointKnot, OperationLeg, OPERATION_JOINTS
from luggage_planning.joint_operation.motion import view_response_digest
from test_saturation_controller import journal, refresh, save
from test_saturation_suffix import synthetic_scenes


def incumbent(pair, *, winding=False):
    events = deepcopy(pair)
    (_, request), (_, response) = events
    start, end = request.legs[0].knots.points
    knots = tuple(JointKnot(p.positions, [.025]*6, p.accelerations, (), i*2*10**9)
                  for i, p in enumerate((start, end)))
    if winding:
        detour = [-3.2, *start.positions[1:]]
        knots = tuple(JointKnot(q, [0.]*6, [0.]*6, (), i*28*10**9)
                      for i, q in enumerate((start.positions, detour, end.positions)))
    leg = OperationLeg('post_place_explore', 'retreat', request.request_id,
                       request.scene_revision, 15, OPERATION_JOINTS, knots)
    request.legs[0] = _wire_leg(leg)
    request.legs[0].load_state_index = 0
    request.route_digest = response.route_digest = sha256(
        json.dumps(leg.trajectory_record(), sort_keys=True).encode()).hexdigest()
    check = response.leg_results[0]
    check.first_invalid_sample = check.n_samples = request.legs[0].n_samples
    check.min_distance_m = [.1]+[float('nan')]*(check.n_samples-1)
    return events


def selection(root, *, adopt=True, use_output=True):
    folder, plan, groups = journal(root)
    events = groups[-1]
    output = events[1:3]
    seed = incumbent(output)
    original, proposed = seed[0][1], output[0][1]
    if not use_output:
        events[3][1].trajectory.joint_trajectory = original.legs[0].knots
        events[4][1].update(route_digest=original.route_digest,
                            native_validation_id=view_response_digest(seed[1][1]))
        events[6][1].update(planned_duration_ns=2*10**9)
        events[9][1].update(stamp_ns=15*10**9, clock_ns=15*10**9)
    verdict = ('current_source_verdict.json', dict(policy='lifecycle_and_world', source_admitted=True,
                                                   checked_revision=1, current_revision=1, world_equal=True))
    decision = dict(reason='CERTIFIED_NET_IMPROVEMENT' if adopt else 'CERTIFICATION_DEADLINE',
                    adopted=adopt, elapsed_s=.5, remaining_s=4.5)
    events[1:3] = [
        *seed, verdict, ('explore_postprocess_input_config.txt', b'1 0 0.01 0.314 0.314 0'),
        ('explore_postprocess_input_scene.cdr', deepcopy(original.load_state_scenes[0])),
        ('explore_postprocess_input_seed.cdr', deepcopy(original.legs[0].knots)),
        ('explore_postprocess_output.cdr', deepcopy(proposed.legs[0].knots)), verdict,
        *output, verdict, ('explore_postprocess.json', decision)]
    return folder, plan, groups


@pytest.mark.parametrize('adopt', [True, False])
@pytest.mark.parametrize('use_output', [True, False])
def test_only_the_selected_trajectory_can_run(tmp_path, adopt, use_output, synthetic_scenes):
    folder, plan, groups = selection(tmp_path, adopt=adopt, use_output=use_output)
    rows = save(folder, groups)
    replay = ControllerReplay({})
    if adopt == use_output:
        replay.verify(folder, plan, rows)
        assert len(replay.dispatches) == 7
    else:
        with pytest.raises(ValueError, match='CONTROLLER_VIEW_SELECTION'):
            replay.verify(folder, plan, rows)


def refreshed_selection(root, adopt, use_output, reason, retries):
    folder, plan, groups = selection(root, adopt=adopt, use_output=use_output)
    events = groups[-1]
    initial = events[1:3]
    optimized = events[9:11]
    tail = events[13:]
    admitted = deepcopy(tail[:2])
    selected, certificate = [v for _, v in (optimized if adopt else initial)]
    admitted[0][1].trajectory.joint_trajectory = selected.legs[0].knots
    admitted[1][1].update(route_digest=selected.route_digest,
                          native_validation_id=view_response_digest(certificate))
    del events[13:]
    for i in range(retries):
        if reason == 'CURRENT_SOURCE_CHANGED':
            events.extend(deepcopy(admitted))
        events.append(('explore_motion_outcome.json', dict(
            attempt=i, success=False, submitted=False, terminal=True, reason=reason)))
        events.extend(refresh())
        chosen = use_output if i+1 == retries else adopt
        pair = deepcopy(optimized if chosen else initial)
        request, response = [value for _, value in pair]
        request.load_state_scenes[0].name = f'updated-{i}'
        response.scene_digest = request.scene_digest = sha256(f'new-{i}'.encode()).hexdigest()
        events.extend(pair)
        for motion in (admitted, tail):
            motion[1][1].update(scene_digest=request.scene_digest, native_validation_id=view_response_digest(response))
    tail[-1][1]['attempt'] = retries
    events.extend(tail)
    return folder, plan, groups


@pytest.mark.parametrize('adopt', [True, False])
@pytest.mark.parametrize('use_output', [True, False])
@pytest.mark.parametrize('reason', ['CURRENT_SOURCE_REFUSED', 'CURRENT_SOURCE_CHANGED'])
@pytest.mark.parametrize('retries', [1, 2])
def test_refresh_recertifies_the_selected_trajectory(
        tmp_path, synthetic_scenes, adopt, use_output, reason, retries):
    folder, plan, groups = refreshed_selection(tmp_path, adopt, use_output, reason, retries)
    rows = save(folder, groups)
    replay = ControllerReplay({'operation_source_refresh_attempts': 3})
    if use_output == adopt:
        replay.verify(folder, plan, rows)
        assert len(replay.dispatches) == 7
    else:
        with pytest.raises(ValueError, match='CONTROLLER_VIEW_SELECTION'):
            replay.verify(folder, plan, rows)
        assert len(replay.dispatches) == 6


@pytest.mark.parametrize('change', ['request_id', 'samples', 'refusal', 'response_id'])
def test_recertification_cannot_erase_an_invalid_selection(tmp_path, synthetic_scenes, change):
    folder, plan, groups = refreshed_selection(tmp_path, True, True, 'CURRENT_SOURCE_REFUSED', 1)
    events = groups[-1]
    request, response = events[9][1], events[10][1]
    if change == 'request_id':
        request.request_id = response.request_id = 'trial:explore:different'
    elif change == 'samples':
        request.legs[0].sample_positions_flat[3] += .05
    elif change == 'refusal':
        response.all_valid = False
    else:
        response.route_digest = 'd'*64
    rows = save(folder, groups)
    with pytest.raises(ValueError, match='CONTROLLER_VIEW_(SELECTION|OPTIMIZER_)'):
        ControllerReplay({}).verify(folder, plan, rows)


@pytest.mark.parametrize('winding', [True, False])
def test_only_excessive_joint_motion_allows_a_corridor_after_refresh(tmp_path, synthetic_scenes, winding):
    folder, plan, groups = journal(tmp_path)
    view = groups[-1]
    original = incumbent(view[1:3], winding=winding)
    request, response, _, admission = [value for _, value in view[1:5]]
    request.request_id += ':corridor'
    response.request_id = request.request_id
    knots = tuple(JointKnot(p.positions, p.velocities, p.accelerations, (), p.time_from_start.sec*10**9)
                  for p in request.legs[0].knots.points)
    leg = OperationLeg('post_place_explore', 'retreat', request.request_id, request.scene_revision,
                       15, OPERATION_JOINTS, knots)
    request.route_digest = response.route_digest = sha256(
        json.dumps(leg.trajectory_record(), sort_keys=True).encode()).hexdigest()
    admission.update(route_digest=request.route_digest, native_validation_id=view_response_digest(response))
    view[1:1] = [
        *original, ('current_source_verdict.json', dict(policy='lifecycle_and_world', source_admitted=True,
                                                        checked_revision=1, current_revision=1, world_equal=False)),
        ('explore_postprocess.json', dict(reason='INPUT_INVALID_OR_STOPPED', adopted=False)),
        *refresh(), *original,
        ('explore_candidate_refused.json', dict(reason='EXPLORATION_EXCESSIVE_JOINT_TRAVEL')),
        ('explore_corridor_recovery.json', dict(request_id=request.request_id))]
    view[-1][1]['attempt'] = 1
    rows = save(folder, groups)
    replay = ControllerReplay({})
    if winding:
        replay.verify(folder, plan, rows)
        assert len(replay.dispatches) == 7
    else:
        with pytest.raises(ValueError, match='CONTROLLER_VIEW_SELECTION'):
            replay.verify(folder, plan, rows)


@pytest.mark.parametrize('fault', [
    'late', 'absent', 'seed', 'no_seed', 'output', 'no_output', 'scene', 'no_scene', 'duplicate',
    'no_gain', 'time_nan', 'time_negative', 'unrecorded', 'second_result', 'no_worker', 'denied',
    'lost_current', 'late_generation', 'late_validation', 'understated_time'])
def test_adoption_requires_both_native_trials_and_net_improvement(tmp_path, synthetic_scenes, fault):
    folder, plan, groups = selection(tmp_path)
    view = groups[-1]
    values = dict(view)
    receipt = values['explore_postprocess.json']
    if fault == 'late':
        view[10] = ('explore_native_late_response', view[10][1])
    elif fault == 'absent':
        del view[10]
    elif fault == 'seed':
        values['explore_postprocess_input_seed.cdr'].points[-1].positions[1] += .01
    elif fault == 'output':
        values['explore_postprocess_output.cdr'].points[0].velocities[0] += .01
    elif fault == 'scene':
        values['explore_postprocess_input_scene.cdr'].name = 'other'
    elif fault in ('no_seed', 'no_output', 'no_scene'):
        del view[{'no_seed': 6, 'no_output': 7, 'no_scene': 5}[fault]]
    elif fault == 'duplicate':
        view.insert(7, view[7])
    elif fault == 'no_gain':
        receipt['elapsed_s'] = 1.
    elif fault == 'time_nan':
        receipt['elapsed_s'] = float('nan')
    elif fault == 'time_negative':
        receipt['elapsed_s'] = -.1
    elif fault == 'unrecorded':
        del view[12]
    elif fault == 'second_result':
        view.insert(12, view[12])
    elif fault == 'no_worker':
        del view[3:12]
    elif fault == 'denied':
        view[2][1].all_valid = False
    elif fault == 'lost_current':
        del view[11]
    elif fault == 'understated_time':
        receipt['elapsed_s'] = 1e-9
    rows = save(folder, groups)
    if fault in ('late_generation', 'late_validation'):
        offset = 10**9 if fault == 'late_generation' else 2*10**9
        end = 'explore_postprocess_output.cdr' if fault == 'late_generation' else 'explore_native_request'
        start = max(i for i, row in enumerate(rows) if row['file'].endswith('_'+end+'.gz'))
        for row in rows[start:]:
            row['monotonic_ns'] += offset
            if 'written_monotonic_ns' in row:
                row['written_monotonic_ns'] += offset
    with pytest.raises(ValueError, match='CONTROLLER_'):
        ControllerReplay({}).verify(folder, plan, rows)
