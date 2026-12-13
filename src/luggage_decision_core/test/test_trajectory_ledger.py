"""Behavioral controls for nested clocks, replay joins and interrupted queries."""
import json
import math
import os
from types import SimpleNamespace

import pytest

from luggage_decision_tools import trajectory_ledger as ledger
from luggage_decision_tools.curobo_peer import binding_sha256
from luggage_decision_tools.decision_rehearsal import exclusive_timing
from luggage_decision_tools.evidence import EvidenceStore, atomic_json, sha256


@pytest.fixture
def carry(tmp_path):
    folder = tmp_path / 'query-00001'
    folder.mkdir()
    scene = b'test-scene'
    inventory = EvidenceStore(tmp_path / 'scenes').cdr('scene.cdr', scene)
    atomic_json(folder / 'scene.json', inventory)
    rows = [[i * .1] * 6 for i in range(6)]
    meta = dict(request_id='test', query_id='query', model_sha256='robot', motion_binding_sha256='model',
                phase='carry', joint_names=list('abcdef'), start=rows[0], goal=rows[-1], guides=rows[1:-1],
                deadline_monotonic=9., scene_sha256=sha256(scene))
    atomic_json(folder / 'query.json', meta)
    identity = sha256((folder / 'query.json').read_bytes() + scene)
    request = dict(phase='carry', identity=identity, joint_names=meta['joint_names'], guide_seeds=[rows],
                   start=rows[0], goal=rows[-1], deadline_monotonic=9., world={'cuboid': {'test': 1}})
    atomic_json(folder / 'request.json', request)
    for i, part in enumerate((rows[:3], rows[2:5], rows[4:])):
        child = folder / f'section-{i}'
        child.mkdir()
        delta = dict(identity=binding_sha256([identity, i, part]), guide_seeds=[part], start=part[0], goal=part[-1])
        atomic_json(child / 'request_delta.json', delta)
        worker = dict(success=True, reason='ok', identity=delta['identity'], joint_names=meta['joint_names'],
                      points=[dict(positions=row) for row in part], import_s=0., read_bind_s=.01,
                      initialize_s=.19, setup_s=.2, solve_s=.5)
        atomic_json(child / 'worker.json', worker)
        sent = (json.dumps(dict(request, **delta), separators=(',', ':')) + '\n').encode()
        received = (json.dumps(worker) + '\n').encode()
        atomic_json(child / 'ipc.json', dict(identity=delta['identity'], begin=1.+i, end=2.+i, expired=False,
                    request_bytes=len(sent), request_sha256=sha256(sent), response_bytes=len(received),
                    response_sha256=sha256(received)))
    atomic_json(folder / 'response.json', dict(identity=identity, joint_names=meta['joint_names'],
                success=True, positions=rows))
    return folder, meta


def test_rebuild_sections_and_deduct_nested_worker_time(carry):
    events = [('world', 1.01, 1.08), ('table', 1.09, 1.10), ('sync', 1.7, 1.75)]
    receipt = ledger._query(*carry, events, True)
    assert receipt['success'] and receipt['repeated_world_bytes'] == 2 * receipt['world_bytes'] > 0
    assert [child['index'] for child in receipt['children']] == [0, 1, 2]
    first = receipt['children'][0]['exclusive_s']
    assert first['solve_s'] == pytest.approx(.45)
    assert first['initialize_s'] == pytest.approx(.11)
    assert sum(first.values()) == pytest.approx(1.)
    old = ledger._query(*carry, [], False)['children'][0]
    assert old['wire_source'] == 'reconstructed'
    assert old['request_bytes'] == receipt['children'][0]['request_bytes']


@pytest.mark.parametrize('failure, expected', [
    ('missing', 'MISSING_SECTION'), ('delta', 'SECTION_BINDING'), ('endpoint', 'RAW_ENDPOINT'),
    ('world', 'REQUEST_BYTES'), ('overlap', 'CLOCK_OVERLAP'),
])
def test_invalid_evidence(carry, failure, expected):
    folder, meta = carry
    child = folder / 'section-1'
    events = []
    if failure == 'missing':
        (child / 'request_delta.json').unlink()
    elif failure == 'delta':
        path = child / 'request_delta.json'
        value = json.loads(path.read_bytes())
        value['goal'][2] += .01
        path.write_text(json.dumps(value))
    elif failure == 'endpoint':
        path = child / 'worker.json'
        value = json.loads(path.read_bytes())
        value['points'][0]['positions'][2] += 2*math.pi
        path.write_text(json.dumps(value))
    elif failure == 'world':
        path = folder / 'request.json'
        value = json.loads(path.read_bytes())
        value['world']['cuboid']['test'] = 2
        path.write_text(json.dumps(value))
    elif failure == 'overlap':
        events = [('world', 1.02, 1.12), ('table', 1.1, 1.2)]
    with pytest.raises(ValueError, match=expected):
        ledger._query(folder, meta, events, failure != 'endpoint')


def test_early_return_preserves_last_child_and_unrun_sections(carry):
    folder, meta = carry
    (folder / 'response.json').unlink()
    atomic_json(folder / 'failure.json', dict(reason='CUROBO_DEADLINE'))
    (folder / 'section-2').rename(folder / 'absent')
    (folder / 'section-1/worker.json').unlink()
    path = folder / 'section-1/ipc.json'
    value = json.loads(path.read_bytes())
    value.update(expired=True, response_bytes=0, response_sha256=sha256(b''))
    path.write_text(json.dumps(value))
    receipt = ledger._query(folder, meta, [], True)
    assert not receipt['success'] and receipt['unexecuted_sections'] == [2]
    last = receipt['children'][-1]
    assert last['index'] == 1 and last['late'] and last['outcome'] == 'interrupted'


def test_late_complete_reply_identified(carry):
    path = carry[0] / 'section-2/ipc.json'
    value = json.loads(path.read_bytes())
    value.update(end=9.01)
    path.write_text(json.dumps(value))
    receipt = ledger._query(*carry, [], True)
    assert receipt['children'][-1]['late']


def test_default_response_and_request_clock_overlap(monkeypatch):
    monkeypatch.delenv('LUGGAGE_TRAJECTORY_PROBE', raising=False)
    args = (dict(timing=dict(synthesis_s=3.)), 0., 1., 4., 5., dict(contact_s=.1))
    default = exclusive_timing(*args)
    assert 'trajectory_clock' not in default
    monkeypatch.setenv('LUGGAGE_TRAJECTORY_PROBE', '1')
    timing = exclusive_timing(*args)
    children = [dict(ipc=dict(begin=1., end=2.), exclusive_s=dict(solve_s=1.)),
                dict(ipc=dict(begin=2., end=3.), exclusive_s=dict(solve_s=1.))]
    parts, error = ledger._clocks(timing, 5., 0., children, {}, .1, .2)
    assert abs(error) <= 1e-6 and parts['gpu_solve_s'] == 2. and parts['solve_and_retime_s'] == 1.
    children[1]['ipc']['begin'] = 1.9
    with pytest.raises(ValueError, match='CLOCK_OVERLAP'):
        ledger._clocks(timing, 5., 0., children, {}, .1, .2)
    timing.pop('trajectory_clock')
    assert timing == default


def test_interrupted_ipc_counts_actual_bytes_and_restores_port(tmp_path):
    port = SimpleNamespace(os=os)
    read_fd, write_fd = os.pipe()

    def query(request):
        port.os.write(write_fd, b'partial')
        port.os.read(read_fd, 2)
        raise TimeoutError

    client = SimpleNamespace(expired_response=None, query=query)
    try:
        with pytest.raises(TimeoutError):
            ledger.trace_query(port, client, tmp_path, dict(identity='request'))
    finally:
        os.close(read_fd)
        os.close(write_fd)
    assert port.os is os
    trace = json.loads((tmp_path / 'ipc.json').read_bytes())
    assert trace['request_bytes'] == 7 and trace['response_bytes'] == 2


def test_disconnect_before_metadata_never_creates_a_proposal(tmp_path):
    atomic_json(tmp_path/'failure.json', dict(reason='unexpected EOF'))
    row = ledger._query(tmp_path, {}, [], True)
    assert not row['success'] and not row['children'] and row['identity'] is None
    assert row['missing'] == ['query.json', 'scene.json', 'request.json']
    atomic_json(tmp_path/'response.json', dict(success=True))
    with pytest.raises(ValueError, match='PARTIAL_QUERY'):
        ledger._query(tmp_path, {}, [], True)


def test_passed_audit_must_match_exact_request(tmp_path):
    atomic_json(tmp_path/'result.json', dict(verdict='PASS'))
    atomic_json(tmp_path/'independent_distance.json', dict(valid=True, invalid_samples=0,
                checked_samples=6, legs=[{}]*6, raw_minimum_m=.01))
    atomic_json(tmp_path/'independent_tilt.json', dict(certified=True, tilt_upper_deg=8.))
    (tmp_path/'audit_request.cdr').write_bytes(b'route-a')
    assert ledger._audit_bound(tmp_path, b'route-a')
    with pytest.raises(ValueError, match='AUDIT_REQUEST_BINDING'):
        ledger._audit_bound(tmp_path, b'route-b')


@pytest.mark.parametrize('field', ['model_sha256', 'motion_backend', 'motion_binding_sha256', 'box_id'])
def test_swapped_manifest(field):
    dto = dict(id='case-A')
    profile = dict(model_sha256='model', motion_backend='traditional', motion_binding_sha256='motion')
    manifest = dict(profile, input_box=dto, box_id='case-A', selected={}, source_scene=dict(sha256='scene'))
    request = dict(profile, boxes=[dto], scene_sha256='scene')
    ledger._bind_certificate(manifest, request, dict(selected={}))
    manifest[field] = 'other'
    with pytest.raises(ValueError, match='CERTIFICATE_BINDING'):
        ledger._bind_certificate(manifest, request, dict(selected={}))


def test_exclusive_lookahead_binding_and_retiming():
    parts = dict(solve_and_retime_s=.2, other_s=.3)
    clock = dict(t_input=1., t_core=2.)
    lines = ['T00_PHASE lookahead -1 1.0 1.1', 'T00_PHASE binding -1 1.1 1.2',
             'T00_PHASE retime 3 1.6 1.7']
    children = [dict(ipc=dict(begin=1.3, end=1.5))]
    spans = ledger._phase_windows(lines, clock, children, parts)
    assert len(spans) == 3 and spans[-1]['leg'] == 3
    assert parts == pytest.approx(dict(solve_and_path_checks_s=.1, other_s=.1,
                                       lookahead_s=.1, binding_s=.1, retime_s=.1))
    with pytest.raises(ValueError, match='OVERLAP'):
        ledger._phase_windows(lines, clock, [dict(ipc=dict(begin=1.5, end=1.65))], {})


def test_transport_timeout_after_completed_retiming():
    imports = dict(contact_s=.1)
    timing = exclusive_timing({}, 1., 1.3, 4.8, 4.9, imports)
    clock = dict(t_input=1.3, t_core=4.8)
    child = dict(elapsed_s=2., ipc=dict(begin=2.8, end=4.8))
    parts, _ = ledger._clocks(timing, 3.9, 1., [child], None, 0., 0.)
    lines = ['T00_PHASE lookahead -1 1.4 1.5', 'T00_PHASE binding -1 1.55 1.6',
             'T00_PHASE retime 0 2.1 2.3']
    ledger._phase_windows(lines, clock, [child], parts, core_available=False)
    assert parts['retime_s'] == pytest.approx(.2)
    assert parts['gpu_interrupted_s'] == pytest.approx(2.)
    assert parts['other_s'] == pytest.approx(1.15)
    assert math.fsum(parts.values()) == pytest.approx(3.9)


@pytest.mark.parametrize('digests, missing, distinct, drift, match', [
    (['a', 'a'], 0, 1, False, True),
    (['a', None, 'a'], 1, 1, False, False),
    (['a', None, 'b'], 1, 2, True, False),
    ([None], 1, 0, False, False),
    ([], 0, 0, False, False),
])
def test_binding_coverage(digests, missing, distinct, drift, match):
    result = ledger.binding_summary([dict(paired_input_and_first_binding=v) for v in digests])
    assert result == dict(n=len(digests), missing=missing, distinct_observed=distinct,
                          drift=drift, complete_match=match)


def test_success_and_latency_are_independent():
    def group(parent, candidate, size=5):
        return dict(parent=dict(n=size, ok=parent), candidate=dict(n=size, ok=candidate),
                    latency_verdict='not_evaluated')

    observed = ledger.classify_comparisons({
        'traditional/A2': group(4, 5), 'curobo/inputs03': group(4, 3),
        'traditional/B2': group(0, 0), 'curobo/A2': group(0, 0),
        'curobo/no_runs': group(0, 0, 0), 'default/no_clock': group(5, 5)})
    assert observed['gpu_no_success'] == ['curobo/A2']
    assert observed['zero_success_both'] == ['curobo/A2', 'traditional/B2']
    assert observed['partial_success'] == ['curobo/inputs03', 'traditional/A2']
    assert len(observed['latency_not_evaluated']) == 6
    assert ledger.classify_comparisons({'traditional/A2': group(0, 0)})['gpu_no_success'] == []
    with pytest.raises(ValueError, match='INVALID_SAMPLE_COUNT'):
        ledger.classify_comparisons({'traditional/A2': group(6, 5)})


@pytest.mark.parametrize('mode', ['default', 'traditional'])
def test_cpu_profile_never_loads_worker_or_cuda(tmp_path, mode):
    """Fresh interpreter, real frozen model, and no subprocess allowed during binding."""
    import subprocess
    import sys
    program = """
import sys
from pathlib import Path
from types import SimpleNamespace

blocked = []
def audit(event, args):
    if event == 'import':
        module = args[0]
        if (module.split('.')[0] in {'torch', 'curobo', 'conda'} or
                module in {'luggage_decision_tools.curobo_bridge', 'luggage_decision_tools.gpu_pair_index'}):
            blocked.append(module)
            raise RuntimeError('GPU_IMPORT')
    if event == 'open' and 'miniconda' in str(args[0]):
        blocked.append(str(args[0]))
        raise RuntimeError('CONDA_ACCESS')
    if event in ('subprocess.Popen', 'os.exec', 'os.posix_spawn', 'os.system'):
        blocked.append(event)
        raise RuntimeError('PROCESS_IN_BINDING')

sys.addaudithook(audit)
from luggage_decision_tools.motion_profile import paired_profile
from luggage_decision_tools.curobo_peer import NATIVE_SHA, BINDING_SHA
evidence = Path('/home/adamliao/work/elfin_humble_ws/docs/status/evidence')
base = evidence/'planning_cpp_joint_decision_mvp/20261212'
explicit = sys.argv[1] == 'traditional'
args = SimpleNamespace(phase='readiness', motion_backend='traditional' if explicit else None,
    decision_rehearsal_unit='inputs03_seed0', motion_rehearsal=False, cert_latency=False, curobo_python=None,
    motion_source=base/'dual_motion/attempt01/integrated/peer-snapshot' if explicit else None,
    robot_config=base/'geometry_notes/dual_backend_1095_01/model1095/s20.yml' if explicit else None)
profile = paired_profile(args)
if explicit:
    assert profile.worker() is None
    urdf = evidence/'planning_p0a_self_collision_repair/20261211/gen2/g2r/inputs03_seed0/self_collision/model.urdf'
    request = profile.bind(SimpleNamespace(ready={'model_sha256': NATIVE_SHA}),urdf,Path(sys.argv[2]))
    assert request == dict(motion_backend='traditional', motion_binding_sha256=BINDING_SHA)
else:
    assert profile is None
assert not blocked, blocked
assert not any(x.split('.')[0] in ('curobo','torch','conda') for x in sys.modules)
"""
    subprocess.run([sys.executable, '-B', '-c', program, mode, str(tmp_path/'binding.json')],
                   check=True, timeout=30)
