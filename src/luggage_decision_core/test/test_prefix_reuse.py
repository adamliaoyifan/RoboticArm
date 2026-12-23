"""Contact-scoped pickup IK through the installed adaptive decision path."""
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import time

import pytest
from ament_index_python import packages
from moveit_msgs.msg import CollisionObject, PlanningScene
from rclpy.serialization import deserialize_message, serialize_message
from shape_msgs.msg import SolidPrimitive

from luggage_decision_tools import size_cases
from luggage_decision_tools.core_client import CoreClient

EVIDENCE = Path(os.environ.get('ELFIN_EVIDENCE_ROOT', '/home/adamliao/work/elfin_humble_ws/docs/status/evidence'))
CAMPAIGN = EVIDENCE/'sim-mainline/p0_capacity_10r.20261219_225914_3afecef8'


def frozen(round_id, index, campaign=CAMPAIGN):
    root = campaign/round_id/'world/operation/prepare/cpp'
    _, folder = sorted((json.loads(f.read_bytes())['operation']['observation_stamp_ns'], f.parent)
                       for f in root.glob('*/identity.json'))[index-1]
    request = json.loads((folder/'input.json').read_bytes())
    request['scene_cdr_path'] = str(folder/'scene.cdr')
    from frozen_policy import with_current_drop_policy
    return with_current_drop_policy(request)


@pytest.fixture
def decide(tmp_path, monkeypatch):
    monkeypatch.setenv('LUGGAGE_DECISION_CHECK_TIMING', '1')
    prefix = Path(packages.get_package_prefix('luggage_decision_core')).parent
    model = CAMPAIGN/'R01/world/operation/prepare/cpp'
    with CoreClient(prefix, tmp_path/'core', urdf=model/'robot.urdf', srdf=model/'robot.srdf') as core:
        def call(request, age=0.):
            out = tmp_path/str(time.monotonic_ns())
            out.mkdir()
            result = core.call(dict(request, request_start_steady_s=time.monotonic()-age,
                                    draft_path=str(out/'draft.cdr'), motion_path=str(out/'motion.cdr'),
                                    failure_path=str(out/'failure.cdr')))
            assert result['status'] != 'INPUT_INVALID', result['reason']
            return result
        yield call


def test_last_nominal_guide_and_shorter_retreat(decide):
    # The P0 witness now clears on g4. This later capture still needs g7.
    request = frozen('R01', 3, EVIDENCE/'sim-mainline/cap_pr123_10r.20261220_102344_4169f08f')
    result = decide(request)
    assert result['complete'] and result['scheduler_version'] == 'contact-scene-prefix-v2'
    attempts = result['attempts']
    assert [a['guide_id'] for a in attempts] == ['g4', 'g5', 'g7']
    prefix = attempts[0]['endpoint_probes'][:3]
    assert [p['endpoint'] for p in prefix] == ['pick_approach', 'pick', 'lift']
    for attempt in attempts:
        probes = attempt['endpoint_probes']
        assert probes[:3] == prefix and probes[3]['seed'] == prefix[-1]['solution']
        assert probes[-2]['endpoint'] == probes[-1]['endpoint'] == 'place_retreat'
        assert not probes[-2]['valid'] and probes[-1]['valid']
    assert result['selected']['chosen_vertical']['retreat_above_release_m'] == pytest.approx(.15)
    search = result['search']
    assert search['pickup_prefix'] == dict(hits=2, failures=0, ik_calls_saved=6, checks_saved=6)
    assert search['route_prefix']['hits'] == 2
    samples = sum(leg['sampled_states'] for leg in result['last_route_diagnostics'][:3])
    assert samples > 0 and search['route_prefix']['samples_saved'] == 2*samples
    for attempt in attempts[1:]:
        for leg in attempt['stage_timings'][:3]:
            assert leg['synthesis_s'] == leg['sample_validation_s'] == 0.
    assert sum(r['visited'] for r in search['bindings']) == 1
    assert search['guides'] == dict(proposed=20, filtered=17, prescreened=3, routed=3)
    assert all(e['probes'] == 1 for e in search['endpoints'] if e['stage'] in
               ('pick_approach', 'pick', 'lift'))
    replay = decide(dict(request, operation='replay_first_attempt'))
    assert replay['offline_replay_only'] and len(replay['attempts']) == 1
    assert 'scheduler_version' not in replay and 'search' not in replay


def test_cargo_guide_after_nominal_failures(decide):
    request = frozen('R10', 2)
    assert request['boxes'][0]['guarded_pickup_departure']
    result = decide(request)
    timing = result['timing']
    checks = sum(row['check_wall_s'] for row in result['check_breakdown'].values())
    assert timing['online_check_s'] == pytest.approx(checks, abs=1e-8, rel=0.)
    measured = checks + timing['ik_prescreen_s'] + timing['synthesis_s'] + timing['core_measured_residual_s']
    assert timing['core_dispatch_s'] == pytest.approx(measured, abs=1e-8, rel=0.)
    assert result['complete'] and result['selected']['chosen_vertical']['guide_id'] == 'c0'
    assert result['attempts'][-2]['guide_id'] == 'g7'
    stats = result['search']
    jobs = sum(r['visited'] for r in stats['bindings'])
    # Five placement/gap jobs use four contacts. The repeated contact
    # crosses a job boundary and must reproduce all three raw branches.
    prefixes = {}
    for attempt in result['attempts']:
        probes = attempt['endpoint_probes']
        key = json.dumps(attempt['box_from_tool'], sort_keys=True)
        assert probes[:3] == prefixes.setdefault(key, probes[:3])
        assert probes[3]['seed'] == probes[2]['solution']
    assert jobs == 5 and len(prefixes) == 4
    hits = len(result['attempts']) - len(prefixes)
    assert stats['pickup_prefix'] == dict(hits=hits, failures=0, ik_calls_saved=3*hits, checks_saved=3*hits)
    pickup = {e['stage']: e['probes'] for e in stats['endpoints'] if e['stage'] in
              ('pick_approach', 'pick', 'lift')}
    assert pickup == dict(pick_approach=4, pick=4, lift=4)
    assert result['search_accounted_bytes'] == 0
    assert result['search_peak_reserved_bytes'] > 6*100000*25*8
    assert len({a.get('release_gap_m', .05) for a in result['attempts']}) > 1


def test_scene_margin_and_raw_seed_require_new_prefix(decide, tmp_path):
    request = frozen('R01', 3)
    request['boxes'][0]['contacts'] = request['boxes'][0]['contacts'][:1]
    request['candidate_limit'] = 1
    original = decide(request)['attempts'][0]['endpoint_probes'][0]
    start = list(request['start'])
    start[5] -= 2 * math.pi
    changed = decide(dict(request, start=start))['attempts'][0]['endpoint_probes'][0]
    assert changed['seed'] == start
    assert changed['solution'][5] == pytest.approx(original['solution'][5] - 2 * math.pi)

    scene = deserialize_message(Path(request['scene_cdr_path']).read_bytes(), PlanningScene)
    obstacle = CollisionObject(id='block_pickup')
    obstacle.header.frame_id = 'world'
    obstacle.pose.orientation.w = 1.
    obstacle.pose.position.x, obstacle.pose.position.y, obstacle.pose.position.z = original['target']['translation']
    obstacle.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[.25, .25, .25])]
    scene.world.collision_objects.append(obstacle)
    raw = serialize_message(scene)
    path = tmp_path/'blocked.cdr'
    path.write_bytes(raw)
    digest = hashlib.sha256(raw).hexdigest()
    blocked = dict(request, scene_cdr_path=str(path), scene_sha256=digest,
                   geometry=dict(request['geometry'], cargo_scene_sha256=digest))
    for modified in (blocked, dict(request, tool_arm_planning_margin_m=10.)):
        failed = decide(modified)
        assert not failed['complete'] and failed['attempts']
        stats = failed['search']
        assert stats['pickup_prefix']['hits'] == 0
        assert stats['pickup_prefix']['failures'] == len(failed['attempts'])
        assert stats['guides']['prescreened'] == sum(row['visited'] for row in stats['bindings'])
        assert all(len(a['endpoint_probes']) == 1 for a in failed['attempts'])
    expired = decide(request, age=6.)
    assert expired['reason'] == 'SEARCH_DEADLINE' and expired['search']['deadline_phase'] == 'placement'
    assert not any(expired['search']['pickup_prefix'].values())
    assert decide(request)['attempts'][0]['endpoint_probes'][0] == original


def test_deadline_inside_pick_ik():
    model = CAMPAIGN/'R01/world/operation/prepare/cpp'
    binary = Path(packages.get_package_prefix('luggage_decision_core'))/'lib/luggage_decision_core/decision_core_controls'
    subprocess.run([binary, model/'robot.urdf', model/'robot.srdf', frozen('R01', 3)['scene_cdr_path']],
                   check=True, timeout=20)


def test_search_config_digest_refusal(tmp_path, monkeypatch):
    share = Path(packages.get_package_share_directory('luggage_decision_core'))
    config = (share/'config/search_config.json').read_bytes()
    assert hashlib.sha256(config).hexdigest() == size_cases.CONFIG_SHA256
    (tmp_path/'config').mkdir()
    (tmp_path/'config/search_config.json').write_bytes(config + b' ')
    monkeypatch.setattr(packages, 'get_package_share_directory', lambda _: str(tmp_path))
    with pytest.raises(ValueError, match='SIZE_SEARCH_CONFIG_MISMATCH'):
        size_cases.write_size_identity(tmp_path, {}, {}, {})


def test_r05_seed_sensitive_opening_ik():
    folder = EVIDENCE/'sim-mainline/w1_capacity_10r.20261223_f58c67d8/R05/world/operation/prepare/cpp'
    terminal = max(folder.glob('*/identity.json'),
                   key=lambda path: json.loads(path.read_bytes())['operation']['observation_stamp_ns'])
    package = Path(packages.get_package_prefix('luggage_decision_core'))
    subprocess.run([package/'lib/luggage_decision_core/decision_endpoint_memo_controls', terminal.parent],
                   check=True, timeout=20)
