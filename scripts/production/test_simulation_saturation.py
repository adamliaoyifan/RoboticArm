"""An uncapped round needs a physical prefix and a distinct terminal refusal."""
from copy import deepcopy
import json
from types import SimpleNamespace

import numpy as np
import pytest

from accept_simulation import evaluate, saturation_summary
from chain_execution import audit_states, load_bearing
from chain_timing import placement_error
from luggage_description.operation_ratios import OperationRatios
from luggage_planning.joint_operation.box_ledger import BoxLedger, BoxReceipt
import newton_clock
from newton_clock import finish_run, saturation_count
from simulation_causes import failure_events
from simulation_receipt import seal
from simulation_verdict import SATURATION_REASON
from test_chain_execution import sequence


def terminal():
    command = ['python', '-u', '-m', 'luggage_newton.bridge', 'bundle', 'world', 'assets', 'python',
               '10', '2500', 'mujoco', 'cycle', 'off', 'both', 'start', 'until-saturation']
    driver = dict(command=['python', 'driver', '--sim-engine', 'mujoco', '--start', '--until-saturation',
                           '--failure-hold-s', '25'],
                  ready_monotonic_s=10.,
                  deadline_monotonic_s=99., terminal_monotonic_s=30.)
    reason = SATURATION_REASON
    owner = dict(stage='driver', code='INCOMPLETE', detail=reason)
    book = BoxLedger()
    book.present('arrival-001', 1)
    book.present('arrival-002', 2)
    book.record(BoxReceipt('arrival-001', 1, 'LOADED', 'plan', 'FULL_CYCLE_CONFIRMED',
                           physical_placed=True, withdrawal_confirmed=True, observation_confirmed=True,
                           motion_terminal=True, empty_confirmed=True, measured_dimensions=(.55, .4, .25)))
    book.record(BoxReceipt('arrival-002', 2, 'FAULT', 'arrival-002:fault', reason))
    ledger = book.report()
    loaded, fault = ledger['receipts']
    first = dict(placed=True, box_receipt=loaded, measured_dimensions=loaded['measured_dimensions'])
    last = dict(placed=None, box_receipt=fault)
    facts = dict(until_saturation=True, completed_boxes=[{}], cycles=[first, last],
                 arrival_ledger=ledger, reason=reason)
    storage = dict(case_limit_bytes=32*1024**3, campaign_limit_bytes=None, campaign_root=None,
                   reserve_bytes=20*1024**3, samples=2, run_bytes=1000, campaign_bytes=None,
                   free_bytes=100*1024**3)
    manifest = dict(run_id='sample', command=command, driver=driver, engine='mujoco',
                    storage=storage, missing=[],
                    terminal_refusal=owner, sensors='both', size_source='simulation_truth',
                    start_authorized=True, until_saturation=True, loaded_boxes=1, box_count=None,
                    steps=500, dt_ms=10, step_limit=2500, session_budget=dict(boxes=None, driver_s=60.),
                    outcome='SATURATION_CAPTURED', capture_complete=True, replay_possible=True)
    return manifest, facts


@pytest.mark.parametrize('damage', ['none', 'over_case', 'over_campaign', 'low_free', 'missing_sample',
                                    'unbound_terminal',
                                    'cancelled', 'storage_error', 'timeout', 'concurrent_writer'])
def test_refusal_cannot_hide_a_second_failure(tmp_path, monkeypatch, damage):
    manifest, facts = terminal()
    manifest['first_failure'] = manifest.pop('terminal_refusal')
    manifest['outcome'] = 'RUNNING'
    path = tmp_path/'operation/driver/manifest.json'
    path.parent.mkdir(parents=True)
    path.write_text(json.dumps(facts))
    storage = manifest['storage']
    if damage == 'over_case':
        storage['run_bytes'] = storage['case_limit_bytes'] + 1
    if damage == 'over_campaign':
        storage.update(campaign_bytes=64*1024**3+1, campaign_limit_bytes=64*1024**3,
                       campaign_root=str(tmp_path.parent))
    if damage == 'low_free':
        storage['free_bytes'] = storage['reserve_bytes'] - 1
    if damage == 'missing_sample':
        storage['samples'] = 1
    errors = dict(cancelled='CANCELLED', storage_error='CAMPAIGN_STORAGE_BUDGET_EXHAUSTED',
                  timeout='BACKEND_WALL_TIMEOUT', concurrent_writer='CONCURRENT_CAMPAIGN_WRITER')
    if damage in errors:
        newton_clock.record_session_failure(manifest, 'backend_stop', errors[damage], damage)
        assert manifest['first_failure']['detail'] == SATURATION_REASON
        assert manifest['secondary_failures'][0]['code'] == errors[damage]
        assert errors[damage] in [e['code'] for e in failure_events(tmp_path, manifest)]
    monkeypatch.setattr(newton_clock, 'validate_failure_capture', lambda *args: 500)
    def verify_terminal(world, report):
        assert world == tmp_path and report == json.loads(path.read_bytes())
        if damage == 'unbound_terminal':
            raise ValueError('SATURATION_OBSERVER')
    monkeypatch.setattr('verify_live_decision.verify_terminal_decision', verify_terminal)
    finish_run(tmp_path, manifest, 'DRIVER_COMPLETED', 2500, tmp_path/'pid')
    if damage == 'none':
        assert manifest['outcome'] == 'SATURATION_CAPTURED'
        assert manifest['capture_complete'] and manifest['replay_possible']
        return
    assert manifest['outcome'] != 'SATURATION_CAPTURED'
    assert not manifest['capture_complete'] and not manifest['replay_possible']
    if damage == 'unbound_terminal':
        assert manifest['missing'] == ['failure capture: SATURATION_OBSERVER']
        return
    manifest['missing'].clear()
    with pytest.raises(ValueError):
        saturation_count(tmp_path, manifest)


@pytest.mark.parametrize('value', [None, {}, 'CANCELLED', [None], [{'code': 'CANCELLED'}]])
def test_malformed_secondary_failure_records_fail_closed(tmp_path, value):
    manifest, _ = terminal()
    manifest['secondary_failures'] = value
    (tmp_path/'manifest.json').write_text(json.dumps(manifest))
    result = evaluate(tmp_path, manifest, seal(tmp_path, manifest['run_id']))
    assert result['verdict'] == 'FAIL'
    assert result['first_failure']['code'] == 'INVALID_SECONDARY_FAILURES'


@pytest.mark.parametrize('fault', ['none', 'missing_driver_flag', 'recorded_cap', 'capped_worker',
    'recorded_count', 'bounded_budget', 'no_completed_boxes', 'wrong_ledger', 'late', 'clock_limit',
    'claimed_loaded', 'unconfirmed_withdrawal', 'rebound_arrival', 'cap_equals', 'unknown_engine',
    'missing_truth', 'timeout', 'execution_started', 'placed_fault', 'collision', 'missing_authorization'])
def test_saturation_requires_distinct_uncapped_terminal_evidence(tmp_path, fault):
    manifest, facts = terminal()
    driver = manifest['driver']
    if fault == 'claimed_loaded':
        facts['cycles'][0]['box_receipt']['physical_placed'] = False
    if fault == 'unconfirmed_withdrawal':
        facts['cycles'][0]['box_receipt']['withdrawal_confirmed'] = False
    if fault == 'rebound_arrival':
        facts['arrival_ledger']['arrivals'][-1]['arrival_id'] = 'arrival-001'
    if fault == 'cap_equals':
        driver['command'].append('--box-count=2')
    if fault == 'unknown_engine':
        driver['command'][3] = 'unknown'
    if fault == 'missing_driver_flag':
        facts.pop('until_saturation')
    if fault == 'recorded_cap':
        driver['command'].extend(['--box-count', '999'])
    if fault == 'capped_worker':
        manifest['command'][-1] = '50'
    if fault == 'recorded_count':
        manifest['box_count'] = 50
    if fault == 'bounded_budget':
        manifest['session_budget']['boxes'] = 50
    if fault == 'no_completed_boxes':
        facts['completed_boxes'].clear()
    if fault == 'wrong_ledger':
        facts['arrival_ledger']['skipped'] = 1
    if fault == 'late':
        driver['terminal_monotonic_s'] = 71.
    if fault == 'clock_limit':
        manifest['steps'] = 2500
    if fault == 'missing_truth':
        manifest['size_source'] = 'measured'
    if fault == 'timeout':
        facts['reason'] = 'RuntimeError:PREPARE:CPP_DECISION_REFUSED:SEARCH_DEADLINE'
    if fault == 'execution_started':
        facts['cycles'][-1]['execute_records'] = ['goal.cdr']
    if fault == 'placed_fault':
        facts['cycles'][-1]['box_receipt']['physical_placed'] = True
    if fault == 'collision':
        (tmp_path/'collision.json').touch()
    if fault == 'missing_authorization':
        manifest['start_authorized'] = False
    path = tmp_path/'operation/driver/manifest.json'
    path.parent.mkdir(parents=True)
    path.write_text(json.dumps(facts))
    if fault == 'none':
        assert saturation_count(tmp_path, manifest) == 1
    else:
        with pytest.raises(ValueError, match='SATURATION'):
            saturation_count(tmp_path, manifest)


def test_sealed_claim_alone_cannot_create_success(tmp_path):
    manifest, _ = terminal()
    (tmp_path/'manifest.json').write_text(json.dumps(manifest))
    pin = seal(tmp_path, manifest['run_id'])
    result = evaluate(tmp_path, manifest, pin)
    assert result['verdict'] == 'FAIL'
    assert result['first_failure']['code'] == 'SATURATION_TERMINAL'
    assert 'saturation' not in result['checks']


GEOMETRY = (np.array([[x, y, z] for x in (-.15, .15) for y in (-.1, .1) for z in (-.1, .1)]),
            np.array([[-1., -1., 0.], [1., 1., 0.]]))


def dynamic_steps():
    rows, events = sequence()
    for row in rows:
        i = row['arrival']['generation'] // 2
        row['bodies'] = row['bodies'][:i+1]
        row['bodies'][0][0] = -.4
        row['pose'][0] = row['bodies'][i][0] = .4 if i else -.4
        row['floor_contacts'] = row['floor_contacts'][:i+1]
        row.update(support_contacts=row['floor_contacts'].copy(), support_pairs=[])
    final = deepcopy(rows[-1])
    final.update(arrival=dict(model_name='carryon_1_5', generation=5), phase='PICKUP',
                 seq=len(rows)+1, sim_ns=(len(rows)+1)*10**7)
    final['pose'][0] = 0.
    final['bodies'].append(final['pose'] + final['twist'])
    final['floor_contacts'].append(0)
    final['support_contacts'].append(0)
    rows.append(final)
    for row in rows:
        row.update(q=[.2]*6, dq=[0.]*6)
        row['clearance'] = dict(seq=row['seq'], sim_ns=row['sim_ns'], gap_m=.03)
    return rows, events


@pytest.mark.parametrize('fault', ['none', 'truncated', 'wrong_row', 'early_row', 'held_load',
                                  'lost_support', 'wrong_clock', 'collision', 'moved_after_refusal',
                                  'motion_on_arrival', 'refusal_drift', 'velocity', 'nonfinite', 'short'])
def test_every_step_including_the_refused_arrival_is_checked(fault):
    rows, events = dynamic_steps()
    if fault == 'truncated':
        rows.pop()
    if fault == 'wrong_row':
        rows[206]['bodies'].pop()
    if fault == 'early_row':
        rows[0]['bodies'].append(rows[0]['bodies'][0])
    if fault == 'held_load':
        rows[1]['support_contacts'][0] = 1
    if fault == 'lost_support':
        rows[-1]['support_contacts'][0] = 0
    if fault == 'wrong_clock':
        rows[45]['clearance']['sim_ns'] -= 1
    if fault == 'collision':
        rows[250]['clearance']['gap_m'] = -.001
    if fault == 'moved_after_refusal':
        rows[-1]['phase'] = 'HELD'
    if fault == 'motion_on_arrival':
        rows[-1]['q'][0] += .01
    if fault == 'refusal_drift':
        for _ in range(50):
            row = deepcopy(rows[-1])
            row['seq'] += 1
            row['sim_ns'] += 10**7
            row['clearance'].update(seq=row['seq'], sim_ns=row['sim_ns'])
            row['q'][1] += .01
            rows.append(row)
    if fault == 'velocity':
        rows[-1]['dq'][3] = .01
    if fault == 'nonfinite':
        rows[-1]['q'][5] = float('nan')
    if fault == 'short':
        rows[-1]['dq'].pop()
    args = rows, events, GEOMETRY, 1, 10**7, 2, len(rows), np.eye(4)
    if fault != 'none':
        with pytest.raises(ValueError):
            audit_states(*args, dynamic=True)
        return
    boxes = audit_states(*args, dynamic=True)
    assert len(boxes) == 2
    assert boxes[0]['settlement']['samples'] == 407
    for box in boxes:
        assert box['settlement']['minimum_support_contacts'] == 1
        box['decision'] = dict(post_place_top_ratio=.8)
    manifest, _ = terminal()
    manifest.update(loaded_boxes=2, operation_ratios_sha256=OperationRatios().digest,
                    resolved=dict(post_place_min_coverage_ratio=.6, min_support_ratio=.6))
    result = saturation_summary(manifest, boxes)
    assert result['refused_arrival'] == 3 and result['minimum_clearance_m'] == .011
    assert result['motion_collisions'] == result['dropped_boxes'] == result['coverage_failures'] == 0
    for gap in (float('nan'), float('inf'), 0, -.01):
        corrupted = deepcopy(boxes)
        corrupted[-1]['session_minimum_motion_clearance_m'] = gap
        with pytest.raises(ValueError, match='SATURATION_GATES'):
            saturation_summary(manifest, corrupted)
    boxes[-1]['decision']['post_place_top_ratio'] = .59
    with pytest.raises(ValueError, match='SATURATION_GATES'):
        saturation_summary(manifest, boxes)


def test_upper_cargo_requires_a_bound_lower_contact():
    row = dict(bodies=[[0., 0., .6], [0., 0., .85]],
               support_contacts=[4, 2], floor_contacts=[4, 0], support_pairs=[[0, 1, 2]])
    assert load_bearing(row, 2) == [4, 2]
    for pairs in ([], [[1, 0, 2]], [[0, 1, 1]], [[0, 1, 1]]*2, [[0, 1, 3]], [[1, 1, 2]]):
        with pytest.raises(ValueError):
            load_bearing(dict(row, support_pairs=pairs), 2)


@pytest.mark.parametrize('stamp', [10, 20, 30])
def test_terminal_joint_feedback_can_bracket_pickup_in_either_order(monkeypatch, stamp):
    from luggage_newton import step_trace, truth_pickup
    from verify_live_decision import _terminal_truth

    arrival = dict(model_name='carryon_4_3', generation=3)
    request = SimpleNamespace(robot_state_stamp_ns=stamp, start_joints=[.25]*6)
    rows = [dict(sim_ns=i*10, seq=i, epoch=4, arrival=arrival, q=[.25]*6, dq=[0.]*6)
            for i in range(1, 4)]
    monkeypatch.setattr(step_trace, 'iter_steps', lambda path: iter(rows))

    def pickup(*args, steps):
        return next(row for row in steps if row['sim_ns'] == 20)

    monkeypatch.setattr(truth_pickup, 'verify_sample', pickup)

    def check():
        return _terminal_truth(None, request, None, arrival, dict(dt_ns=10, epoch=4))

    assert check()['sim_ns'] == 20
    row = rows[stamp//10-1]
    for damage in (dict(epoch=5), dict(arrival=dict(generation=1)), dict(dq=[.1]*6),
                   dict(q=[.1]*6), dict(seq=0)):
        with monkeypatch.context() as patch:
            for key, value in damage.items():
                patch.setitem(row, key, value)
            with pytest.raises(ValueError, match='SATURATION_JOINT_STEP'):
                check()
    request.robot_state_stamp_ns += 1
    with pytest.raises(ValueError, match='SATURATION_JOINT_STEP'):
        check()


def test_physical_error_uses_only_the_certified_vertical_interval():
    plan = dict(target_container_m=[1., 2., 1.05], predicted_settlement_interval_m=[.025, .029])
    def error(x, height):
        return placement_error(dict(final_pose_container_xyz_xyzw=[x, 2., height]), plan)
    assert error(1., 1.023) == pytest.approx(0.)
    assert error(1.021, 1.023) > .02
    assert error(1., 1.) > .02
    del plan['predicted_settlement_interval_m']
    assert error(1., 1.023) == pytest.approx(.027)
