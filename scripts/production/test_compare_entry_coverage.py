import json
from types import SimpleNamespace

import pytest

from compare_entry_coverage import (check_blockers, check_views, compare, metrics,
                                    select, survey_views, timings)
from simulation_receipt import seal


def case(name, layers=(4, 5, 3, 0), supported=9, observed=.7, seconds=20):
    row = dict(pair={'scene': 'A'}, run_id=name, request_id='r', map_sha256='a'*64,
               upper_unknown_fraction=.55, scan_s=seconds, first_wait_s=seconds+2)
    row.update(metrics(row, dict(row, static_layers=list(layers), supported_count=supported,
                                 observed_fraction=observed, reference_sha256='c'*64,
                                 union=dict(loaded=dict(cells=100 if observed is not None else 0,
                                                        observed=round(100*(observed or 0)))))))
    return row


def test_coverage_only_and_capacity_tradeoffs_keep_default():
    cases = dict(default=case('a'), surface=case('b', observed=.99),
                 single_sweep=case('c', (5, 5, 4, 1), supported=8),
                 v2=case('d', (4, 4, 3, 0), supported=10))
    assert select(cases) == 'default'


def test_rank_supported_then_static_then_observed_then_time():
    cases = dict(default=case('a'), surface=case('b', supported=11),
                 single_sweep=case('c', (4, 5, 3, 1), 10, .8, 17))
    assert select(cases) == 'surface'
    candidate = cases['single_sweep']
    candidate['supported_count'] = 11
    assert select(cases) == 'single_sweep'
    cases['surface'] = case('b', (4, 5, 3, 1), 11, .9)
    assert select(cases) == 'surface'
    candidate['observed_fraction'] = .9
    assert select(cases) == 'single_sweep'
    assert candidate['first_wait_delta_s'] == -3 and candidate['fourth_layer'] == 1


def test_scene_mismatch_and_duplicate_run():
    with pytest.raises(ValueError):
        select(dict(default=case('a'), surface=dict(case('b'), pair={'scene': 'B'})))
    with pytest.raises(ValueError):
        select(dict(default=case('a'), surface=case('a')))


@pytest.mark.parametrize('change', [dict(request_id='other'), dict(map_sha256='b'*64),
                                    dict(upper_unknown_fraction=.54), dict(static_layers=[0]*3),
                                    dict(supported_count=True), dict(observed_fraction=float('nan'))])
def test_wrong_summary_rejected(change):
    row = case('a')
    with pytest.raises(ValueError):
        metrics(row, dict(row, **change))


def test_partial_map_keeps_unknown_blocked():
    volume = SimpleNamespace(dimensions_xyz=(1, 1, 79), resolution_m=.02,
                             origin_container=(0, 0, .53), active=(True,)*79,
                             states=bytes([1]*65 + [0]*7 + [1]*7))
    block = dict(lower=[0, 0, 1.83], upper=[.02, .02, 1.97], state=0)
    assert check_blockers(volume, [block]) == .5
    with pytest.raises(ValueError):
        check_blockers(volume, [])


def test_one_sweep_is_one_capture_and_requires_echo():
    source = dict(scene_revision='scene', config_digest='d', geometry_hash='g', epoch='1',
                  validity_generation=1, map_revision=1, observed_revision=2, last_integrated_stamp_ns=30)
    view = dict(source, view='sweep', input_stamp_ns=20, arrival_stamp_ns=12)
    frame = dict(header_ns=20, stamp_min_ns=14, stamp_max_ns=19, epoch=3, n_hits=4, n_dense=10, wire_sha256='a'*64)
    check_views([view], [frame], 3, 1, dict(source), source)
    assert view['hits'] == 4
    for views, frames, limit in [([view, view], [frame], 1),
                                 ([view, dict(view, view='other')], [frame], 4),
                                 ([view], [], 1), ([view], [dict(frame, n_hits=0)], 1),
                                 ([view], [frame, frame], 1)]:
        with pytest.raises(ValueError):
            check_views(views, frames, 3, limit, dict(source), source)


@pytest.mark.parametrize('result', ['projected', 'observed'])
def test_intent_or_claim_without_integrated_cdr_is_not_a_measurement(tmp_path, result):
    from hashlib import sha256
    raw = json.dumps(dict(stage='view_result', result=result, view='projected',
                          integration=None)).encode()
    (tmp_path/'0001_entry_survey.json.cdr').write_bytes(raw)
    row = dict(file='0001_entry_survey.json.cdr', bytes=len(raw), sha256=sha256(raw).hexdigest(),
               boundary='entry_survey.json')
    with pytest.raises(ValueError):
        survey_views(tmp_path, [row], None, 'scene', None)


def test_driver_duration_limits():
    def stage(name, start, length):
        return dict(stage=name, begin=start, elapsed_s=length, outcome='pass')
    stages = [stage('entry_survey', 1, 600), stage('entry_survey_view', 2, 120),
              stage('entry_survey_return_pick', 481, 119)]
    assert timings(stages, 'surface', 1, 602, 500) == dict(view_s=[120], return_s=119,
                                                     scan_s=600, first_wait_s=601)
    with pytest.raises(ValueError):
        timings(stages, 'surface', 1, 602, 480)
    for idx, change in [(0, dict(elapsed_s=601)), (1, dict(elapsed_s=121)),
                        (2, dict(begin=482)), (2, dict(outcome='refused'))]:
        bad = stages.copy()
        bad[idx] = dict(stages[idx], **change)
        with pytest.raises(ValueError):
            timings(bad, 'surface', 1, 603, 500)


def test_changed_sealed_world_never_selects_a_winner(tmp_path):
    path = tmp_path/'manifest.json'
    path.write_text(json.dumps(dict(run_id='a')))
    pin = seal(tmp_path, 'a')
    (tmp_path/'acceptance.json').write_text(json.dumps(dict(seal_sha256=pin)))
    path.write_text(json.dumps(dict(run_id='a', capture_complete=True)))
    report = compare([('default', tmp_path, '-')])
    assert report['selected'] is None
    assert 'SEALED_EVIDENCE_CHANGED' in report['issues']['default']
    assert report['issues']['surface'] == 'MISSING_WORLD'


def test_two_receipts_in_one_scan_cannot_count_as_two_views():
    source = dict(scene_revision='scene', config_digest='d', geometry_hash='g', epoch='1',
                  validity_generation=1, map_revision=1, observed_revision=3, last_integrated_stamp_ns=20)
    a = dict(source, view='a', arrival_stamp_ns=10, input_stamp_ns=13,
             observed_revision=2, last_integrated_stamp_ns=13)
    b = dict(source, view='b', arrival_stamp_ns=15, input_stamp_ns=17)
    frame = dict(header_ns=20, stamp_min_ns=11, stamp_max_ns=19, epoch=3,
                 n_hits=4, n_dense=10, wire_sha256='a'*64)
    with pytest.raises(ValueError):
        check_views([a, b], [frame], 3, 4, dict(source), source)


def test_missing_coverage_cannot_win_on_scan_time():
    with pytest.raises(ValueError):
        select(dict(default=case('a'), surface=case('b', supported=10, observed=None)))


@pytest.mark.parametrize('result', ['observed', 'projected'])
def test_partial_survey_needs_measured_result_even_with_receipt(tmp_path, monkeypatch, result):
    from hashlib import sha256
    from luggage_mapping.source import OperationMapSource
    from luggage_sim_runtime.entry_survey import EntrySurveySettings
    from rclpy.serialization import serialize_message
    from uld_occ_observer.msg import SnapshotIdentity, UpdateReceipt

    identity = dict(map_revision=1, observed_revision=2, last_integrated_stamp_ns=30,
                    geometry_hash='g', config_digest='d'*64, clock_domain='ros')
    receipt = UpdateReceipt(status='INTEGRATED', input_stamp_ns=30, sensor_id='livox',
                            observation_id='30', raw_points=4, accepted_points=2, free_keys=1,
                            identity=SnapshotIdentity(epoch=1, **identity))
    source = OperationMapSource(epoch='1', scene_revision='s', validity_generation=1,
                                content_sha256='c'*64, **identity)
    claim = dict(arrival_stamp_ns=20, sensor_id='livox', observation_id='30', input_stamp_ns=30,
                 epoch='1', scene_revision='s', validity_generation=1, receipt_status='INTEGRATED',
                 before_observed_revision=0, before_last_integrated_stamp_ns=0, receipt_map_revision=1,
                 content_sha256='c'*64, **{k: v for k, v in identity.items() if k != 'clock_domain'})
    coverage = dict(complete=False, unknown_keys=[3])
    monkeypatch.setattr('compare_entry_coverage.snapshot', lambda *args: SimpleNamespace(source=source))
    monkeypatch.setattr('luggage_mapping.entry_coverage.evaluate_entry_coverage',
                        lambda snap: SimpleNamespace(record=lambda: coverage))
    rows = []

    def append(name, raw):
        filename = f'{len(rows):04d}_{name}.cdr'
        (tmp_path/filename).write_bytes(raw)
        rows.append(dict(boundary=name, file=filename, bytes=len(raw), sha256=sha256(raw).hexdigest()))

    append('observer_get_snapshot_response', b'fixture')
    append('entry_survey_integrated_receipt', serialize_message(receipt))
    settings = EntrySurveySettings(schema='uld_entry_survey_v2', max_views=1, strict_per_view_evidence=True)
    for event in [dict(stage='after_view', coverage=coverage),
                  dict(stage='view_result', result=result, elapsed_s=10, view='sweep',
                       actual_newly_confirmed=None, integration=claim),
                  dict(stage='final', coverage=coverage),
                  dict(stage='complete', coverage=coverage, policy=settings.schema,
                       survey_completed=True, tried=['sweep'])]:
        if event['stage'] == 'final':
            append('observer_get_snapshot_response', b'fixture')
        append('entry_survey.json', json.dumps(event).encode())
    if result == 'projected':
        with pytest.raises(ValueError):
            survey_views(tmp_path, rows, None, 's', settings)
    else:
        views, final = survey_views(tmp_path, rows, None, 's', settings)
        assert len(views) == 1 and views[0]['accepted_points'] == 2
        assert views[0]['newly_confirmed'] is None and final['observed_revision'] == 2


@pytest.mark.parametrize('field,value', [('reference_sha256', 'd'*64), ('reference_cells', 20)])
def test_winner_requires_identical_sweep_reference(field, value):
    changed = case('b', supported=10)
    changed[field] = value
    with pytest.raises(ValueError, match='SWEEP'):
        select(dict(default=case('a'), surface=changed))


def test_incomplete_world_with_intact_seal_retains_its_failure_class(tmp_path):
    identity = dict(run_id='a', engine='mujoco')
    (tmp_path/'manifest.json').write_text(json.dumps(dict(identity, capture_complete=False)))
    pin = seal(tmp_path, 'a')
    (tmp_path/'acceptance.json').write_text(json.dumps(dict(identity, seal_sha256=pin)))
    report = compare([('default', tmp_path, '-')])
    assert report['selected'] is None
    assert report['issues']['default'] == 'INCOMPLETE_WORLD'
