"""Measured-surface ROI and opt-in view ordering without live ROS."""
from dataclasses import asdict
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

import luggage_sim_runtime.entry_view_intent as selector
import luggage_sim_runtime.entry_survey as survey
from luggage_sim_runtime.entry_survey import EntrySurveySettings, EntryViewContext, surface_unknown_roi


def test_surface_roi_uses_only_active_unknown_near_sensor_occupied():
    nx, ny, nz = 5, 5, 5
    states = np.ones((nz, ny, nx), dtype=np.uint8)
    sources = np.ones_like(states)
    active = np.ones_like(states, dtype=bool)
    states[2, 2, 2] = 2
    states[1, 0, 0] = 2
    sources[1, 0, 0] = 3  # structure cannot establish a cargo surface
    states[2, 2, 3] = 0  # lateral hole at measured top
    states[3, 2, 2] = 0  # above the measured top
    states[4, 2, 2] = 0
    active[4, 2, 2] = False
    states[2, 0, 0] = 0  # unknown near structure only
    snapshot = NS(volume=NS(dimensions_xyz=(nx, ny, nz), states=states.tobytes(),
                            evidence_sources=sources.tobytes(), active=tuple(active.flat)))
    keys, count, occupied = surface_unknown_roi(snapshot)
    assert set(keys) == {(3, 2, 2), (2, 2, 3)}
    assert count == 2 and occupied == 1


def test_surface_config_is_opt_in_strict_v2():
    raw = asdict(EntrySurveySettings())
    assert EntrySurveySettings.from_record({k: v for k, v in raw.items()
                                            if k != 'prefer_surface_views'}).prefer_surface_views is False
    with pytest.raises(ValueError):
        EntrySurveySettings.from_record({**raw, 'prefer_surface_views': True})
    with pytest.raises(ValueError):
        EntrySurveySettings.from_record({**raw, 'schema': 'uld_entry_survey_v2',
                                         'prefer_surface_views': True})
    path = Path(__file__).resolve().parents[3] / 'scripts/production/config/entry_survey_surface.json'
    config = EntrySurveySettings.load(path)
    assert config.prefer_surface_views and config.strict_per_view_evidence
    assert config.max_views == 4


def test_survey_passes_measured_roi_only_after_first_attempt(monkeypatch):
    shape = (4, 3, 3)
    states = np.ones(shape, dtype=np.uint8)
    states[1, 1, 1] = 2
    states[2, 1, 1] = 0
    source = NS(producer='observer', epoch='1', scene_revision='scene',
                geometry_hash='geometry', config_digest='config', validity_generation=1,
                observed_revision=1, last_integrated_stamp_ns=1, map_revision=1)
    volume = NS(source=source, origin_container=(0., 0., 0.), resolution_m=.02,
                dimensions_xyz=(3, 3, 4), active=tuple([True]*states.size),
                states=states.tobytes(), evidence_sources=np.ones(shape, dtype=np.uint8).tobytes())
    snapshot = NS(source=source, volume=volume)
    coverage = NS(complete=False, unknown_keys=(22,), source_counts=(('sensor', 1),),
                  record=lambda: {'complete': False})
    monkeypatch.setattr(survey, 'evaluate_entry_coverage', lambda _: coverage)

    class Ports:
        epoch = 1
        contexts = []
        records = []

        def begin(self, deadline):
            pass

        def capture(self, deadline):
            return snapshot

        def observe(self, context, deadline):
            self.contexts.append(context)
            context.selected = 'view'+str(len(self.contexts))
            raise RuntimeError('INITIAL_OBSERVATION_IK_REFUSED:fixture')

        def return_to_pick(self, deadline):
            pass

        def record(self, row):
            self.records.append(row)

    ports = Ports()
    settings = EntrySurveySettings.from_record({**asdict(EntrySurveySettings()),
        'schema': 'uld_entry_survey_v2', 'max_views': 3,
        'strict_per_view_evidence': True, 'prefer_surface_views': True})
    assert survey.run_entry_survey(ports, settings, clock=lambda: 0.) is snapshot
    assert ports.contexts[0].target_keys is None
    assert [context.target_keys for context in ports.contexts[1:]] == [((1, 1, 2),)]*2
    assert [context.prefer_surface_views for context in ports.contexts] == [False, True, True]
    assert [row['unknown_near_observed_surface'] for row in ports.records
            if row['stage'] == 'surface_roi'] == [1, 1]


def test_generic_first_then_two_distinct_elevated_central_downward_views(monkeypatch):
    def pose(tag, x, y, z):
        return NS(tag=tag, pose=NS(position=NS(x=x, y=y, z=z)))
    pool = [('generic', pose(0, 1., 0., 1.)),
            ('side', pose(1, 1., .4, 1.5)),
            ('center_roll_a', pose(2, 1., 0., 1.5)),
            ('center_roll_b', pose(3, .5, 0., 1.5))]
    inputs = NS(corners=np.array([[0., -.5, .5], [0., .5, .5],
                                  [0., .5, 1.5], [0., -.5, 1.5]]),
                axes=np.eye(3), targets=np.array([[0., 0., 1.2], [0., .1, 1.3],
                                                   [0., -.1, 1.4], [0., 0., 1.6]]), record={})
    masks = {0: [1, 1, 1, 1], 1: [1, 1, 1, 0], 2: [1, 1, 1, 0], 3: [1, 1, 0, 0]}
    inputs.visibility = lambda hint, **kw: np.array(masks[hint[0]], dtype=bool)
    monkeypatch.setattr(selector, 'ObservationViewInputs', lambda *a, **kw: inputs)
    monkeypatch.setattr(selector, 'entry_intent_pool', lambda *a, **kw: pool)
    monkeypatch.setattr(selector, 'refine', lambda m, n, s, p: ([p.tag], {'status': 'fixture'}))
    records = []
    chosen = []
    for attempt in range(3):
        context = EntryViewContext(1, object(), frozenset(chosen),
                                   target_keys=((0, 0, 0), (1, 0, 0)) if attempt else None,
                                   surface_roi_count=9 if attempt else 0,
                                   prefer_surface_views=bool(attempt))
        _, _, _, detail = selector.select_entry_intent(
            launch={'observer_inputs': {'integrated_sensors': ['rgbd', 'lidar']}},
            context=context, scene=None, model=None, intrinsics=None, joint_names=['j'],
            measured=NS(name=['j'], position=[0.]), baseline=pool[0][1],
            deadline=10., clock=lambda: 0., record=records.append)
        chosen.append(context.selected)
        if attempt:
            assert detail['surface_roi'] == {'unknown_count': 9, 'sampled_targets': 2,
                                             'selected_visible_downward': 3 if attempt == 1 else 2}
    assert chosen == ['generic', 'center_roll_a', 'center_roll_b']
    assert all(row.get('prediction_only') for row in records)


def test_lidar_only_followup_ranks_total_visible_above_downward_count(monkeypatch):
    def pose(tag, x, y, z):
        return NS(tag=tag, pose=NS(position=NS(x=x, y=y, z=z)))
    top_view = pose(6.222379719630304, 1., 0., 1.657)
    low_flip = pose(2.069759584705002, .5, 0., 1.4)
    pool = [('entry_high', top_view), ('entry_low_flip', low_flip)]
    inputs = NS(corners=np.array([[0., -.5, .5], [0., .5, .5],
                                  [0., .5, 1.5], [0., -.5, 1.5]]),
                axes=np.eye(3),
                targets=np.concatenate([np.tile([0., 0., 1.], (227, 1)),
                                        np.tile([0., 0., 1.45], (466, 1))]),
                record={})
    # Recorded tradeoff (37a51204 job01): 260 visible all downward vs 693 visible
    # with 227 downward; the 693-visible view must win on lidar-only follow-ups.
    high_mask = np.zeros(693, dtype=bool)
    high_mask[:260] = True
    masks = {top_view.tag: high_mask, low_flip.tag: np.ones(693, dtype=bool)}
    inputs.visibility = lambda hint, **kw: masks[hint[0]]
    monkeypatch.setattr(selector, 'ObservationViewInputs', lambda *a, **kw: inputs)
    monkeypatch.setattr(selector, 'entry_intent_pool', lambda *a, **kw: pool)
    monkeypatch.setattr(selector, 'refine', lambda m, n, s, p: ([p.tag], {'status': 'fixture'}))
    records = []
    context = EntryViewContext(1, object(), frozenset({'generic'}),
                               target_keys=((0, 0, 1),), surface_roi_count=9,
                               prefer_surface_views=True)
    selected, _, _, detail = selector.select_entry_intent(
        launch={'observer_inputs': {'integrated_sensors': ['lidar']}},
        context=context, scene=None, model=None, intrinsics=None, joint_names=['j'],
        measured=NS(name=['j'], position=[0.]), baseline=top_view,
        deadline=10., clock=lambda: 0., record=records.append)
    assert selected is low_flip
    assert detail['surface_roi'] == {'unknown_count': 9, 'sampled_targets': 1,
                                     'selected_visible_downward': 227}
    assert all(row.get('prediction_only') for row in records)
