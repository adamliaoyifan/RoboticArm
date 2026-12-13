"""Request-local diagnostics through the installed native decision process."""
import hashlib
import json
from pathlib import Path
import time

import pytest
from ament_index_python.packages import get_package_prefix
from luggage_msgs.srv import ValidateRouteV2
from rclpy.serialization import deserialize_message, serialize_message

from luggage_decision_tools.core_client import CoreClient

ARCHIVE = Path('/home/adamliao/work/elfin_humble_ws/docs/status/evidence/'
               'planning_cpp_joint_decision_mvp/20261211/attempt03/matrix06/inputs03_seed0/decision')
FLAG = 'LUGGAGE_DECISION_CHECK_TIMING'
CLOCKS = ('bounds_s', 'boolean_s', 'proof_s', 'distance_self_s', 'tolerant_s', 'residual_s')


def client(tmp_path):
    prefix = Path(get_package_prefix('luggage_decision_core')).parent
    assert prefix == Path(__file__).resolve().parents[3] / 'install-cpp-joint-mvp'
    model = json.loads((ARCHIVE / 'box01/manifest.json').read_text())['result']['model_resources']
    return CoreClient(prefix, tmp_path / 'core', urdf=model['urdf'], srdf=model['srdf'])


def breakdown(result):
    stages = result['check_breakdown']
    assert set(stages) == {'endpoint', 'geometry', 'timed'}
    for row in stages.values():
        assert row['checks'] == row['bounds_rejects'] + row['boolean_queries']
        assert row['boolean_queries'] == row['distance_queries']
        assert row['distance_queries'] == row['exact_distance_queries'] + row['distance_bound_hits']
        assert row['distance_bound_hits'] <= row['proof_attempts'] <= row['distance_queries']
        assert min(row[key] for key in CLOCKS) >= 0
        assert sum(row[key] for key in CLOCKS) == pytest.approx(row['check_wall_s'], abs=1e-9)
        assert 0 <= row['distance_self_s'] <= row['exact_check_s'] <= row['check_wall_s']
        if not row['checks']:
            assert row['check_wall_s'] == 0
    return stages


def scene_request(core, route, index, tmp_path):
    leg = next(leg for leg in route.legs if leg.load_state_index == index)
    raw = serialize_message(route.load_state_scenes[index])
    path = tmp_path / f'phase{index}.cdr'
    path.write_bytes(raw)
    return dict(operation='scene', q=list(leg.sample_positions_flat[:6]), margin_m=.002,
                exact_distance=False, scene_cdr_path=str(path), scene_sha256=hashlib.sha256(raw).hexdigest(),
                observation_identity=f'phase-{index}', model_sha256=core.ready['model_sha256'])


def test_default_keeps_original_response(tmp_path, monkeypatch):
    monkeypatch.delenv(FLAG, raising=False)
    route = deserialize_message((ARCHIVE / 'wire/request.cdr').read_bytes(), ValidateRouteV2.Request)
    with client(tmp_path) as core:
        result = core.call(scene_request(core, route, 0, tmp_path))
        assert result['valid'] and 'check_breakdown' not in result


def test_queries_reset_on_cache_hit_phase_change_and_bounds_failure(tmp_path, monkeypatch):
    monkeypatch.setenv(FLAG, '1')
    route = deserialize_message((ARCHIVE / 'wire/request.cdr').read_bytes(), ValidateRouteV2.Request)
    with client(tmp_path) as core:
        for index in (0, 1, 2, 0):
            request = scene_request(core, route, index, tmp_path)
            first = core.call(request)
            assert first['valid'] and not first['cache_hit']
            counted = breakdown(first)['geometry']
            assert counted['checks'] == counted['exact_distance_queries'] == 1
            assert counted['distance_self_s'] > 0
            repeat = core.call(request)
            assert repeat['valid'] and repeat['cache_hit']
            counted = breakdown(repeat)['geometry']
            assert counted['checks'] == counted['distance_bound_hits'] == 1
            assert counted['exact_check_s'] == 0
            invalid = core.call(dict(request, q=[100.] * 6))
            assert not invalid['valid'] and invalid['reason'] == 'RAW_JOINT_BOUNDS'
            assert 'certificate' not in invalid and not invalid['execution_authority']
            row = breakdown(invalid)['geometry']
            assert row['checks'] == row['bounds_rejects'] == 1
            assert row['distance_queries'] == row['tolerant_queries'] == 0


def test_decision_stages_and_expired_request_in_same_process(tmp_path, monkeypatch):
    monkeypatch.setenv(FLAG, '1')
    request = json.loads((ARCHIVE / 'core_input.json').read_text())
    request.update(direct_certification=False, capture_folder=str(tmp_path / 'wire'),
                   draft_path=str(tmp_path / 'draft.cdr'))
    with client(tmp_path) as core:
        result = core.call(dict(request, request_start_steady_s=time.monotonic()))
        assert result['complete'] and not result.get('certificate')
        stages = breakdown(result)
        assert stages['endpoint']['checks'] > 0 and stages['geometry']['checks'] > 0
        assert stages['timed']['checks'] == sum(leg['sampled_states'] for leg in result['last_route_diagnostics'])
        assert sum(v['check_wall_s'] for v in stages.values()) == pytest.approx(
            result['timing']['online_check_s'], abs=1e-7)
        expired = core.call(dict(request, request_start_steady_s=time.monotonic() - 11.))
        assert not expired['complete'] and expired['reason'] == 'SEARCH_DEADLINE'
        assert not expired.get('certificate') and not expired['execution_authority']
        assert all(v['checks'] == 0 for v in breakdown(expired).values())
