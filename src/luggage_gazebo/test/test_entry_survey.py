"""Complete-volume and bounded scheduling controls, with a controllable clock."""
from dataclasses import asdict, replace
import json
from types import SimpleNamespace as NS

import pytest

from luggage_gazebo.entry_survey import EntrySurveySettings, run_entry_survey, NoRemainingEntryView
from luggage_mapping.snapshot import MapSnapshot, MapVolume
from luggage_mapping.source import OperationMapSource
from luggage_mapping.surface import ConfirmedSurface


def snapshot(unknown=(), *, revision=1, epoch=1, authority=''):
    source = OperationMapSource('scene', 'hull', epoch, revision, revision, revision,
        'a'*64, 'ros', 1, 'b'*64, verified_empty_sha256=authority)
    states = bytes(0 if i in unknown else 1 for i in range(8))
    evidence = bytes(0 if i in unknown else (4 if authority else 1) for i in range(8))
    surface = ConfirmedSurface(json.dumps(dict(scene_revision='scene', geometry_hash='hull',
        map_revision=revision, content_digest=source.content_sha256)).encode(), b'',
        json.dumps(dict(source='observer', observer_source=asdict(source))).encode())
    return MapSnapshot(source, surface, MapVolume(source, .1, (0., 0., .53), (2, 2, 2),
                                                states, (True,)*8, evidence))


class Ports:
    def __init__(self, snapshots, *, failure=None, move_s=1):
        self.snapshots = iter(snapshots)
        self.epoch = 1
        self.now = 0.
        self.events = []
        self.records = []
        self.failure = failure
        self.move_s = move_s

    def begin(self, deadline):
        self.events.append(('begin', deadline))

    def capture(self, deadline):
        self.events.append(('capture', deadline))
        return next(self.snapshots)

    def observe(self, context, deadline):
        context.selected = 'view'+str(len(context.tried))
        self.events.append(('observe', deadline, context.selected, context.tried))
        self.now += self.move_s
        if self.failure:
            raise self.failure

    def return_to_pick(self, deadline):
        self.events.append(('return', deadline))

    def record(self, value):
        self.records.append(value)

    def run(self):
        return run_entry_survey(self, EntrySurveySettings(), clock=lambda: self.now)


def test_union_from_actual_snapshots_completes_then_returns_and_rechecks():
    ports = Ports([snapshot((0, 1)), snapshot((1,), revision=2), snapshot(revision=3), snapshot(revision=4)])
    assert ports.run().source.map_revision == 4
    assert [e[0] for e in ports.events] == ['begin','capture','observe','capture','observe','capture','return','capture']
    assert [r['actual_newly_confirmed'] for r in ports.records if r['stage']=='view_result'] == [1, 1]
    assert ports.records[-1]['motion_permission'] is False


def test_already_confirmed_prior_needs_no_view_but_final_check_and_return():
    ports = Ports([snapshot(authority='c'*64), snapshot(revision=2, authority='c'*64)])
    ports.run()
    assert [e[0] for e in ports.events] == ['begin','capture','return','capture']


def test_single_unknown_no_gain_exhausts_four_unique_views_and_fails():
    ports = Ports([snapshot((7,), revision=i+1) for i in range(6)])
    with pytest.raises(RuntimeError, match='ENTRY_SURVEY_INCOMPLETE'):
        ports.run()
    views = [e for e in ports.events if e[0]=='observe']
    assert len(views) == len({e[2] for e in views}) == 4
    assert [e for e in ports.events if e[0]=='return'] == [('return', 600.)]
    assert all(r['actual_newly_confirmed']==0 for r in ports.records if r['stage']=='view_result')


def test_final_loss_of_coverage_refuses_after_successful_views():
    ports = Ports([snapshot((7,)), snapshot(revision=2), snapshot((3,), revision=3)])
    with pytest.raises(RuntimeError, match='ENTRY_SURVEY_INCOMPLETE'):
        ports.run()


def test_empty_start_can_bootstrap_with_one_baseline_observation():
    ports = Ports([None, snapshot(revision=2), snapshot(revision=3)])
    ports.run()
    assert sum(e[0]=='observe' for e in ports.events) == 1


def test_never_created_map_returns_and_refuses():
    ports = Ports([None, None, None])
    calls = []
    def observe(context, deadline):
        calls.append(context.tried)
        if context.tried:
            raise NoRemainingEntryView()
        context.selected = 'baseline'
    ports.observe = observe
    with pytest.raises(RuntimeError, match='ENTRY_SURVEY_INCOMPLETE'):
        ports.run()
    assert len(calls)==2 and ports.events[-2][0]=='return'


@pytest.mark.parametrize('failure', [RuntimeError('OBSERVE_MOVEIT:-6'), TimeoutError('action'), ValueError('identity')])
def test_uncertain_motion_does_not_dispatch_another_view_or_return(failure):
    ports = Ports([snapshot((0,))], failure=failure)
    with pytest.raises(type(failure), match=str(failure)):
        ports.run()
    assert [e[0] for e in ports.events] == ['begin','capture','observe']


def test_explicit_ik_refusal_consumes_intent_without_hidden_motion_retry():
    ports = Ports([snapshot((7,), revision=i+1) for i in range(6)],
                  failure=RuntimeError('INITIAL_OBSERVATION_IK_REFUSED:-31'))
    with pytest.raises(RuntimeError, match='ENTRY_SURVEY_INCOMPLETE'):
        ports.run()
    assert sum(e[0]=='observe' for e in ports.events) == 4


def test_return_failure_cannot_be_covered_by_previous_complete_snapshot():
    ports = Ports([snapshot()])
    def fail(deadline):
        raise RuntimeError('RETURN_FAULT')
    ports.return_to_pick = fail
    with pytest.raises(RuntimeError, match='RETURN_FAULT'):
        ports.run()
    assert ports.records[-1]['stage']=='failed'


@pytest.mark.parametrize('second', [snapshot(epoch=2), snapshot(revision=1)])
def test_identity_change_or_sensor_rollback_stops(second):
    ports = Ports([snapshot((7,), revision=2), second])
    with pytest.raises(RuntimeError, match='IDENTITY_CHANGED|EVIDENCE_ROLLBACK'):
        ports.run()


def test_time_is_shared_and_return_reserve_is_not_replenished():
    ports = Ports([snapshot((7,), revision=i+1) for i in range(6)], move_s=119)
    with pytest.raises(RuntimeError, match='ENTRY_SURVEY_INCOMPLETE'):
        ports.run()
    assert [e[1] for e in ports.events if e[0]=='observe'] == [120.,239.,358.,477.]
    assert [e[1] for e in ports.events if e[0]=='return'] == [600.]


def test_late_callback_cannot_report_success():
    ports = Ports([snapshot((7,)), snapshot()], move_s=601)
    with pytest.raises(TimeoutError, match='ENTRY_SURVEY_DEADLINE'):
        ports.run()
    assert not any(e[0]=='return' for e in ports.events)


@pytest.mark.parametrize('field,value', [('max_views',5),('max_views',True),('total_budget_s',float('nan')),
    ('return_reserve_s',119),('total_budget_s',601),('view_budget_s',121),('schema','old')])
def test_invalid_policy_refuses(field,value):
    raw=asdict(EntrySurveySettings());raw[field]=value
    with pytest.raises(ValueError):
        EntrySurveySettings.from_record(raw)


def test_v2_partial_sensor_map_returns_unchanged_without_motion_permission():
    snapshots = [snapshot((7,), revision=i+1) for i in range(6)]
    ports = Ports(snapshots)
    settings = EntrySurveySettings.from_record({**asdict(EntrySurveySettings()),
                                               'schema': 'uld_entry_survey_v2'})
    result = run_entry_survey(ports, settings, clock=lambda: ports.now)
    assert result is snapshots[-1]
    assert result.volume.states[7] == 0
    assert sum(e[0] == 'observe' for e in ports.events) == 4
    assert sum(e[0] == 'return' for e in ports.events) == 1
    final = ports.records[-1]
    assert final['survey_completed'] and not final['coverage']['complete']
    assert final['coverage']['unknown_keys'] == [7]
    assert final['motion_permission'] is False


@pytest.mark.parametrize('case', ['unknown', 'legacy', 'verified_only'])
def test_v2_requires_actual_in_domain_sensor_evidence(case):
    sample = snapshot(tuple(range(8))) if case == 'unknown' else snapshot(authority='c'*64)
    if case == 'legacy':
        sample = replace(sample, volume=replace(sample.volume, evidence_sources=bytes([2]*8)))
    ports = Ports([sample]*6)
    with pytest.raises(RuntimeError, match='ENTRY_SURVEY_NO_OBSERVED_CELLS'):
        run_entry_survey(ports, EntrySurveySettings(schema='uld_entry_survey_v2'), clock=lambda: ports.now)


def test_v2_final_map_change_retains_new_unknown_for_planner():
    ports = Ports([snapshot(), snapshot((3,), revision=2)])
    result = run_entry_survey(ports, EntrySurveySettings(schema='uld_entry_survey_v2'), clock=lambda: ports.now)
    assert result.volume.states[3] == 0
    assert ports.records[-1]['coverage']['unknown_keys'] == [3]


def test_v2_identity_failure_is_not_partial_coverage_success():
    ports = Ports([snapshot((7,)), snapshot((7,), epoch=2)])
    with pytest.raises(RuntimeError, match='ENTRY_SURVEY_IDENTITY_CHANGED'):
        run_entry_survey(ports, EntrySurveySettings(schema='uld_entry_survey_v2'), clock=lambda: ports.now)
