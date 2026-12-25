"""Reconcile a frozen refusal with a fresh offline native search, without editing its archive."""
from copy import deepcopy
import json
from pathlib import Path
import subprocess

import pytest

import verify_live_decision as audit


ROOT = (Path(__file__).resolve().parents[2] / 'docs/status/evidence/sim-mainline'
        / 'closure_w2_10r.20261224_5feb1513')
pytestmark = pytest.mark.skipif(not ROOT.is_dir(), reason='5feb1513 captures not installed')


def capture(round_id):
    world = ROOT/round_id/'world'
    driver = world/'operation/driver'
    facts = json.loads((driver/'manifest.json').read_bytes())
    sent, received = facts['cycles'][-1]['prepare_records']
    request = audit.deserialize_message((driver/sent).read_bytes(), audit.PrepareJointOperationV2.Request)
    reply = audit.deserialize_message((driver/received).read_bytes(), audit.PrepareJointOperationV2.Response)
    folder = world/'operation/prepare/cpp'/audit.sha256(request.request_id.encode())
    inputs, result = [json.loads((folder/name).read_bytes()) for name in ('input.json', 'result.json')]
    return world, facts, folder, request, reply, inputs, result


@pytest.mark.parametrize('fault', ['duplicate', 'gap', 'probe'])
def test_refusal_cannot_reuse_aggregate_counts(monkeypatch, fault):
    world, facts, folder, _, _, _, result = capture('R06')
    attempts = result['attempts']
    if fault == 'duplicate':
        result['attempts'] = [deepcopy(attempts[0]) for _ in attempts]
    elif fault == 'gap':
        attempts[0]['release_gap_m'] = 15.
    else:
        del attempts[0]['endpoint_probes'][-1]['target']
    original = Path.read_bytes
    changed = json.dumps(result).encode()
    monkeypatch.setattr(Path, 'read_bytes', lambda p: changed if p == folder/'result.json' else original(p))
    with pytest.raises(ValueError, match='SATURATION_ATTEMPT'):
        audit.verify_terminal_decision(world, facts)


@pytest.fixture(scope='module')
def trace():
    _, facts, folder, _, _, inputs, result = capture('R06')
    replay = audit._replay_terminal_search(folder, inputs)
    generation = len(facts['cycles'])
    audit._compare_terminal_search(result, replay, generation)
    return result, replay, generation


@pytest.mark.parametrize('path', [
    ('placement', 'box_id'),
    ('placement', 'admissible_gaps_m'),
    ('placement', 'support_authority'),
    ('placement', 'container_from_box', 'translation', 0),
    ('placement', 'lower', 0),
    ('placement', 'support_ratio'),
    ('box_from_tool', 'quaternion_xyzw', 3),
    ('pick_contact_offset_box_m', 1),
    ('contact_point_tool_m', 2),
    ('world_from_pick_tool', 'translation', 2),
    ('world_from_release_tool', 'translation', 2),
    ('guide_id',),
    ('pedestal_overflight',),
    ('completed_legs',),
    ('failed_leg_index',),
    ('motion_failure', 'recorded'),
    ('stage_timings', -1, 'leg_index'),
    ('endpoint_probes', 0, 'endpoint'),
    ('endpoint_probes', 1, 'target', 'translation', 1),
    ('endpoint_probes', -1, 'valid'),
    ('endpoint_probes', -1, 'iterations'),
    ('endpoint_probes', -1, 'seed', 0),
    ('endpoint_probes', -1, 'solution', 2),
    ('endpoint_probes', -1, 'raw_branch_distance_rad'),
    ('endpoint_probes', -1, 'reason'),
])
def test_single_attempt_substitution(trace, path):
    result, replay, generation = trace
    altered = deepcopy(result)
    target = altered['attempts'][-1]
    for key in path[:-1]:
        target = target[key]
    key = path[-1]
    old = target[key]
    if type(old) is bool:
        target[key] = not old
    elif isinstance(old, (int, float)):
        target[key] = old + 1
    elif isinstance(old, list):
        target[key] = [15.]
    else:
        target[key] = 'forged'
    with pytest.raises(ValueError, match='SATURATION_ATTEMPT'):
        audit._compare_terminal_search(altered, replay, generation)


@pytest.mark.parametrize('fault', ['order', 'interior_copy', 'truncated', 'missing_seed_history',
                                   'failed_probe', 'counter_type', 'invented_gap', 'substituted_failure'])
def test_order_and_complete_probe_witnesses(trace, fault):
    result, replay, generation = trace
    altered = deepcopy(result)
    attempts = altered['attempts']
    first = attempts[0]
    probes = first['endpoint_probes']
    if fault == 'order':
        attempts.reverse()
    elif fault == 'interior_copy':
        attempts[len(attempts)//2] = first
    elif fault == 'truncated':
        attempts.pop()
    elif fault == 'missing_seed_history':
        del probes[-1]['seeds']
    elif fault == 'failed_probe':
        probes.pop()
    elif fault == 'counter_type':
        first['completed_legs'] = False  # Equal to zero in Python, a different wire type.
    elif fault == 'invented_gap':
        first['release_gap_m'] = next(g for g in first['placement']['admissible_gaps_m']
                                      if g != first.get('release_gap_m', .05))
    else:
        first['reason'] = 'SCENE_COLLISION'
    with pytest.raises(ValueError, match='SATURATION_ATTEMPT'):
        audit._compare_terminal_search(altered, replay, generation)


@pytest.mark.parametrize('fault', ['bindings', 'placements', 'endpoint_counts', 'endpoint_reason',
                                   'prefix', 'memo', 'route', 'guides', 'empty', 'generation'])
def test_reconciles_whole_search_against_observation(trace, fault):
    result, replay, generation = trace
    altered = deepcopy(result)
    search = altered['search']
    if fault == 'bindings':
        search['bindings'].pop()
    elif fault == 'placements':
        for key in ('admitted', 'visited', 'generated'):
            search['placements'][key]['by_layer_yaw'][0]['bottom_z_container'] += .01
    elif fault == 'endpoint_counts':
        search['endpoints'][0]['probes'] += 1
    elif fault == 'endpoint_reason':
        next(e for e in search['endpoints'] if e['terminal_failures'])['terminal_failures'].clear()
    elif fault == 'prefix':
        search['pickup_prefix']['hits'] += 1
    elif fault == 'memo':
        search['endpoint_memo']['hits'] += 1
    elif fault == 'route':
        altered['last_route_diagnostics'][0]['sampled_states'] += 1
    elif fault == 'guides':
        search['guides']['proposed'] += 1
        search['guides']['filtered'] += 1
    elif fault == 'empty':
        empty = capture('R05')[-1]
        altered.update(search=empty['search'], attempts=[])
    else:
        altered['scene_generation'] += 1
    with pytest.raises(ValueError, match='SATURATION_(SEARCH_TRACE|SCENE_GENERATION)'):
        audit._compare_terminal_search(altered, replay, generation)


def test_native_empty_pool_remains_a_healthy_refusal():
    _, facts, folder, request, reply, inputs, result = capture('R05')
    assert not result['attempts'] and not result['search']['bindings']
    audit._terminal_search(result, reply, request, inputs, folder, len(facts['cycles']))


@pytest.mark.parametrize('field', ['direct_certification', 'motion_backend', 'capture_folder'])
def test_external_replay_options_are_never_forwarded(field):
    _, _, folder, _, _, inputs, _ = capture('R06')
    inputs[field] = True
    with pytest.raises(ValueError, match='SATURATION_REPLAY_INPUT'):
        audit._replay_terminal_search(folder, inputs)


@pytest.mark.parametrize('field', ['velocity', 'acceleration'])
def test_search_cannot_claim_stricter_timing_limits(field):
    _, _, folder, _, _, inputs, _ = capture('R06')
    inputs['timing_limits'][field] *= .5
    with pytest.raises(ValueError, match='SATURATION_REPLAY_LIMITS'):
        audit._replay_terminal_search(folder, inputs)


@pytest.mark.parametrize('fault', ['deadline', 'unavailable', 'selected', 'wrong_model'])
def test_unconfirmed_native_replay_fails_closed(monkeypatch, fault):
    _, facts, folder, request, reply, inputs, result = capture('R06')
    monkeypatch.setenv('ELFIN_DIRECT_CERTIFICATION', '1')
    monkeypatch.setenv('ELFIN_MOTION_FD', '5')

    def interrupted(command, *, input, env, **options):
        replay = json.loads(input)
        assert replay['operation'] == 'decide'
        assert 'ELFIN_DIRECT_CERTIFICATION' not in env and 'ELFIN_MOTION_FD' not in env
        assert 'motion_path' not in replay and 'request_start_steady_s' not in replay
        assert Path(options['cwd'])/replay['draft_path'] != folder/'draft.cdr'
        if fault == 'unavailable':
            raise subprocess.TimeoutExpired(command, 35)
        ready = dict(ready=True, model_sha256=inputs['model_sha256'] if fault != 'wrong_model' else '0'*64)
        response = dict(complete=fault == 'selected', search=dict(deadline_phase='prescreen' if fault == 'deadline' else ''),
                        reason='SEARCH_DEADLINE' if fault == 'deadline' else '')
        return subprocess.CompletedProcess(command, 0, ('\n'.join(map(json.dumps, [ready, response]))).encode())

    monkeypatch.setattr(subprocess, 'run', interrupted)
    with pytest.raises(ValueError, match='SATURATION_REPLAY_'):
        audit._terminal_search(result, reply, request, inputs, folder, len(facts['cycles']))


def test_timing_noise_is_allowed_but_overrun_is_not(trace):
    result, replay, generation = trace
    changed = deepcopy(result)
    changed['search']['wall_s']['placement'] *= .8
    audit._compare_terminal_search(changed, replay, generation)
    changed['search']['wall_s']['placement'] = 1200.
    with pytest.raises(ValueError, match='SATURATION_SEARCH_TIMING'):
        audit._compare_terminal_search(changed, replay, generation)
