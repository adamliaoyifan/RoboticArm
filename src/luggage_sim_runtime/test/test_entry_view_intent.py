"""Ordering controls; prediction and native motion admission remain separate."""
from pathlib import Path
from types import SimpleNamespace as NS
import numpy as np
import pytest

import luggage_sim_runtime.entry_view_intent as selector
from luggage_sim_runtime.entry_survey import EntryViewContext, NoRemainingEntryView


def test_remaining_gain_then_travel_then_pool_order(monkeypatch):
    pool = [('baseline',0), ('half_center_center_aim',1), ('half_plus_center_aim',2), ('half_minus_center_aim',3)]
    inputs = NS(corners=None, axes=None, record={}, visibility=lambda hint, **kw: np.ones(4 if hint[0]>0 else 8))
    monkeypatch.setattr(selector, 'ObservationViewInputs', lambda *a,**kw: inputs)
    monkeypatch.setattr(selector, 'entry_intent_pool', lambda *a: pool)
    monkeypatch.setattr(selector, 'refine', lambda m,n,s,p: ([p], {'status':'fixture'}))
    measured = NS(name=['j'], position=[0.])
    records=[]
    def choose(tried):
        context=EntryViewContext(1, object(), frozenset(tried))
        result=selector.select_entry_intent(launch={'observer_inputs':{'integrated_sensors':['rgbd']}}, context=context, scene=None, model=None,
            intrinsics=None, joint_names=['j'], measured=measured, baseline=0, deadline=10,
            clock=lambda:0, record=records.append)
        return context.selected, result
    assert choose([])[0]=='baseline'
    assert choose(['baseline'])[0]=='half_center_center_aim'
    assert choose(['baseline','half_center_center_aim'])[0]=='half_plus_center_aim'
    with pytest.raises(NoRemainingEntryView):
        choose([name for name,_ in pool])
    assert all(row['prediction_only'] for row in records)


def test_missing_snapshot_uses_baseline_once_and_does_not_claim_coverage(monkeypatch):
    monkeypatch.setattr(selector, 'refine', lambda *a: (None, {'status':'not_converged'}))
    context=EntryViewContext(1,None,frozenset())
    kwargs=dict(launch={}, context=context, scene=None, model=None, intrinsics=None,
        joint_names=[], measured=None, baseline='pose', deadline=1, clock=lambda:0, record=lambda r:None)
    assert selector.select_entry_intent(**kwargs)[0]=='pose'
    assert context.selected=='baseline'
    context.tried=frozenset(['baseline'])
    with pytest.raises(NoRemainingEntryView):
        selector.select_entry_intent(**kwargs)


@pytest.mark.parametrize('bounds,scores,winner,fully_scored', [
    ([18, 14, 10], [18, 14, 10], 'p0', [0]),
    ([18, 14, 10], [4, 9, 1], 'p1', [0, 1, 2]),
])
def test_visibility_bounds_prune_work_without_accepting_an_occluded_leader(
        monkeypatch, bounds, scores, winner, fully_scored):
    calls = []
    def visibility(hint, *, include_robot_occlusion=True):
        index = hint[0]
        if include_robot_occlusion:
            calls.append(index)
        return np.ones((scores if include_robot_occlusion else bounds)[index])
    inputs = NS(corners=None, axes=None, record={}, visibility=visibility)
    monkeypatch.setattr(selector, 'ObservationViewInputs', lambda *a, **kw: inputs)
    monkeypatch.setattr(selector, 'entry_intent_pool', lambda *a: [('p'+str(i), i) for i in range(3)])
    monkeypatch.setattr(selector, 'refine', lambda m, n, s, p: ([p], {'status':'fixture'}))
    context = EntryViewContext(1, object(), frozenset())
    records = []
    selector.select_entry_intent(launch={'observer_inputs':{'integrated_sensors':['rgbd']}},
        context=context, scene=None, model=None, intrinsics=None, joint_names=['j'],
        measured=NS(name=['j'],position=[0.]), baseline=None, deadline=10,
        clock=lambda:0, record=records.append)
    assert context.selected == winner
    assert calls == fully_scored
    assert records[0]['stage'] == 'coarse_ranked'
    assert all(r['prediction_only'] for r in records)


def test_lidar_entry_pool_adds_inverted_roll_and_demotes_box_collisions(monkeypatch):
    from geometry_msgs.msg import PoseStamped
    from scipy.spatial.transform import Rotation
    from luggage_planning.geometry.observation_intents import entry_intent_pool

    corners = np.array([[0., -0.5, 0.5], [0., 0.5, 0.5], [0., 0.5, 1.5], [0., -0.5, 1.5]])
    axes = np.array([[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]])
    baseline = PoseStamped()
    baseline.header.frame_id = 'world'
    baseline.pose.position.x, baseline.pose.position.y, baseline.pose.position.z = 1.0, 0.0, 1.0
    baseline.pose.orientation.w = 1.0

    std_pool = entry_intent_pool(baseline, corners, axes)
    lidar_pool = entry_intent_pool(baseline, corners, axes, include_inverted_roll=True)
    assert len(std_pool) == 27
    assert len(lidar_pool) == 45
    flip_names = [name for name, _ in lidar_pool[27:]]
    assert len(flip_names) == 18 and all(name.startswith('entry_flip_') for name in flip_names)
    # Inverted roll puts optical +Y along -up (camera upright -> livox +Z upward).
    flip_pose = dict(lidar_pool)['entry_flip_d0_u1_v1'].pose.orientation
    rot = Rotation.from_quat([flip_pose.x, flip_pose.y, flip_pose.z, flip_pose.w]).as_matrix()
    assert rot[2, 1] < -0.99

    # Scene-box collision pre-screen demotes colliding candidates below clear ones.
    inputs = NS(
        corners=corners, axes=axes, record={},
        visibility=lambda hint, **kw: np.ones(10 if hint[0] == 0 else 6),
        scene_box_collision=lambda hint: 'mid360_mount_frame->pickup_platform' if hint[0] == 0 else None,
    )
    monkeypatch.setattr(selector, 'ObservationViewInputs', lambda *a, **kw: inputs)
    monkeypatch.setattr(selector, 'entry_intent_pool', lambda *a, **kw: (
        [('colliding_high', 0), ('clear_flip', 1)] if kw.get('include_inverted_roll') else []))
    monkeypatch.setattr(selector, 'refine', lambda m, n, s, p: ([p], {'status': 'fixture'}))
    context = EntryViewContext(1, object(), frozenset())
    records = []
    selector.select_entry_intent(
        launch={'observer_inputs': {'integrated_sensors': ['lidar']}},
        context=context, scene=None, model=None, intrinsics=None,
        joint_names=['j'], measured=NS(name=['j'], position=[0.]),
        baseline=baseline, deadline=10, clock=lambda: 0, record=records.append)
    assert context.selected == 'clear_flip'
    by_name = {c['name']: c for c in records[-1]['candidates']}
    assert by_name['colliding_high']['scene_box_collision'] == 'mid360_mount_frame->pickup_platform'
    assert by_name['clear_flip']['scene_box_collision'] is None


@pytest.mark.parametrize('gains, expected', [
    ((851, 863, 841), 'shorter'),
    ((810, 863, 841), 'highest'),
    ((851, 900, 880), 'highest'),
])
def test_lidar_shorter_travel_only_near_best_gain(monkeypatch, gains, expected):
    # F2 view two. The third view is near the runner-up but outside the best band.
    pool = [('shorter', 5.76), ('highest', 6.03), ('low', 5.57)]
    gain = dict(zip((pose for _, pose in pool), gains))
    inputs = NS(corners=None, axes=None, record={},
                visibility=lambda hint, **kw: np.ones(gain[hint[0]]))
    monkeypatch.setattr(selector, 'ObservationViewInputs', lambda *a, **kw: inputs)
    monkeypatch.setattr(selector, 'entry_intent_pool', lambda *a, **kw: pool)
    monkeypatch.setattr(selector, 'refine', lambda m, n, s, p: ([p], {}))
    context = EntryViewContext(1, object(), frozenset())
    selector.select_entry_intent(
        launch={'observer_inputs': {'integrated_sensors': ['lidar']}},
        context=context, scene=None, model=None, intrinsics=None,
        joint_names=['j'], measured=NS(name=['j'], position=[0.]),
        baseline=None, deadline=10, clock=lambda: 0, record=lambda row: None)
    assert context.selected == expected
    # G ten-box: retain full-gain dual-sensor ordering even for a close pair.
    context = EntryViewContext(1, object(), frozenset())
    selector.select_entry_intent(
        launch={'observer_inputs': {'integrated_sensors': ['rgbd', 'lidar']}},
        context=context, scene=None, model=None, intrinsics=None,
        joint_names=['j'], measured=NS(name=['j'], position=[0.]),
        baseline=None, deadline=10, clock=lambda: 0, record=lambda row: None)
    assert context.selected == 'highest'


def test_first_lidar_grazing_trial_uses_livox_origin_and_visible_downward_rays(monkeypatch):
    from luggage_sim_runtime.entry_survey import EntrySurveySettings
    profiles = Path(__file__).resolve().parents[3] / 'scripts/production/config'
    config = EntrySurveySettings.load(profiles / 'entry_survey_grazing.json')
    assert config.min_grazing_deg == 15.
    assert EntrySurveySettings.load(profiles / 'entry_survey_discrete.json').min_grazing_deg == 0.
    pool = [('low', .06), ('high', .3), ('hidden', .5)]
    def fk(joints, path):
        assert path == 'livox'
        frame = np.eye(4)
        frame[2, 3] = joints[0]
        return frame
    def visibility(hint, include_robot_occlusion=True):
        if include_robot_occlusion and hint[0] == .5:
            return np.zeros(3, dtype=bool)
        return np.array([True, hint[0] != .3, True])
    model = NS(robot=NS(tcp=fk))
    inputs = NS(corners=None, axes=np.eye(3), record={}, visibility=visibility,
                sensor_paths={'lidar': 'livox'}, targets=np.array([[1., 0, 0], [1., 0, .1], [1., 0, 1.]]))
    monkeypatch.setattr(selector, 'ObservationViewInputs', lambda *a, **kw: inputs)
    monkeypatch.setattr(selector, 'entry_intent_pool', lambda *a, **kw: pool)
    monkeypatch.setattr(selector, 'refine', lambda m, n, s, p: ([p], {}))
    for angle, expected in [(0., 'low'), (15., 'high')]:
        context = EntryViewContext(1, object(), frozenset(), min_grazing_deg=angle)
        selector.select_entry_intent(
            launch={'observer_inputs': {'integrated_sensors': ['lidar']}},
            context=context, scene=None, model=model, intrinsics=None,
            joint_names=['j'], measured=NS(name=['j'], position=[0.]),
            baseline=None, deadline=10, clock=lambda: 0, record=lambda row: None)
        assert context.selected == expected
