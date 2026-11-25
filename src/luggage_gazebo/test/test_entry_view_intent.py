"""Ordering controls; prediction and native motion admission remain separate."""
from types import SimpleNamespace as NS
import numpy as np
import pytest

import luggage_gazebo.entry_view_intent as selector
from luggage_gazebo.entry_survey import EntryViewContext, NoRemainingEntryView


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
