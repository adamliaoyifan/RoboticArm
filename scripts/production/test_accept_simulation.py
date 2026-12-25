import hashlib
import json
import os
import shutil
from pathlib import Path
import subprocess
import sys

import pytest

HERE = Path(__file__).resolve().parent
CASES = json.loads((HERE/'acceptance_cases_v1.json').read_bytes())
HISTORY = os.environ.get('NEWTON_HISTORY')


def invoke(root, *args):
    result = subprocess.run([sys.executable, HERE/'accept_simulation.py', root, *args],
                            capture_output=True, text=True, timeout=45)
    assert result.stdout, result.stderr
    report = json.loads(result.stdout)
    assert result.returncode == report['exit_code']
    return report


def inventory(folder):
    return {str(f.relative_to(folder)): hashlib.sha256(f.read_bytes()).hexdigest()
            for f in folder.rglob('*') if f.is_file()}


@pytest.mark.skipif(not HISTORY, reason='requires archived NEWTON_HISTORY')
@pytest.mark.parametrize('key', CASES)
def test_history_is_read_only_and_reproducible(key):
    root = Path(HISTORY)/key/'world'
    before = inventory(root)
    result = invoke(root)
    assert invoke(root) == result
    assert inventory(root) == before
    verdict, code, *matches = CASES[key]
    assert result['verdict'] == verdict
    assert result['exit_code'] == {'PASS': 0, 'CANCELLED': 130}.get(verdict, 1)
    event = result['first_failure']
    if code is None:
        assert event is None
        assert result['checks']['decision']['top_ratio'] == matches[0]/475
        assert result['stages']['physics']['status'] == 'PASS'
    else:
        assert event['code'] == code
        if matches:
            assert (event['counts']['matched_columns'], event['counts']['expected_columns']) == (matches[0], 475)
        if verdict == 'REFUSED':
            assert event['counts']['execute_goals'] == event['counts']['vacuum_requests'] == 0
            assert 'SEARCH_DEADLINE' in event['detail']
        if key.endswith('dual25'):
            assert result['raw_outcome'] == 'CLOCK_FAILED'


@pytest.mark.skipif(not HISTORY, reason='requires archived NEWTON_HISTORY')
@pytest.mark.parametrize('path,prior', [
    ('19-architecture/8707dada/Ccapacity/world', 2),
    ('../sim-mainline/w1_capacity_10r.20261223_f58c67d8/R05/world', 5)])
def test_manifest_and_world_identify_the_same_sealed_refusal(path, prior):
    root = Path(HISTORY)/path
    result = invoke(root)
    assert invoke(root/'manifest.json') == result
    assert result['seal_sha256'] == hashlib.sha256((root/'evidence.json').read_bytes()).hexdigest()
    assert result['exit_code'] == 1 and result['verdict'] == 'REFUSED'
    assert result['first_failure']['code'] == 'NATIVE_REFUSAL'
    assert result['first_failure']['counts'] == dict(
        completed_boxes=prior, execute_goals=0, vacuum_requests=0,
        prior_execute_goals=prior, prior_vacuum_requests=2*prior)


@pytest.mark.parametrize('payload', ['{}', '[]', 'invalid', '{"outcome":"FULL_CYCLE_PASS"}'])
def test_labels_or_malformed_manifests_cannot_prove_acceptance(tmp_path, payload):
    (tmp_path/'manifest.json').write_text(payload)
    assert invoke(tmp_path)['verdict'] == 'FAIL'


def test_missing_required_stage_blocks_cycle():
    from simulation_verdict import STAGES, report

    checks = {name: dict(evidence=[name]) for name in STAGES if name != 'physics'}
    row = report(dict(engine='newton', sensors='both', start_authorized=True), None, checks, [])
    assert row['verdict'] == 'FAIL'
    assert row['stages']['physics']['status'] == 'MISSING'


@pytest.mark.parametrize('fault', ['missing', 'crash', 'timeout', 'foreign', 'partial'])
def test_runner_cannot_accept_an_unbound_judge_response(tmp_path, monkeypatch, fault):
    from simulation_receipt import adjudicate

    manifest = dict(run_id='current', engine='newton', sensors='both', start_authorized=True)
    (tmp_path/'manifest.json').write_text(json.dumps(manifest))

    def judge(cmd, **kwargs):
        if fault == 'timeout':
            raise subprocess.TimeoutExpired(cmd, kwargs['timeout'])
        output = json.dumps(dict(schema_version=1, run_id='stale', seal_sha256=cmd[-1],
                                 exit_code=0, verdict='PASS'))
        if fault == 'partial':
            output = json.dumps(dict(schema_version=1, run_id='current', seal_sha256=cmd[-1],
                                     mode='production', exit_code=0, verdict='PASS',
                                     first_failure=None, secondary_failures=[], stages={}))
        if fault in ('foreign', 'partial'):
            provisional = Path(cmd[cmd.index('--output')+1])
            assert not provisional.is_relative_to(tmp_path)
            provisional.write_text(output)
        return subprocess.CompletedProcess(cmd, -11 if fault == 'crash' else 0, output, '')

    monkeypatch.setattr('simulation_receipt._run_judge', judge)
    assert adjudicate(tmp_path, manifest) == 1
    row = json.loads((tmp_path/'acceptance.json').read_bytes())
    assert row['verdict'] == 'FAIL'
    assert row['first_failure']['code'] == {
        'foreign': 'AUDIT_OUTPUT_MISMATCH', 'partial': 'AUDIT_OUTPUT_MISMATCH',
        'timeout': 'AUDIT_FAILED'
    }.get(fault, 'AUDIT_OUTPUT_MISSING')


def test_seal_binds_identity_paths_and_content(tmp_path):
    from simulation_receipt import seal, verify_seal

    root = tmp_path/'world'
    root.mkdir()
    manifest = dict(run_id='new')
    raw = root/'manifest.json'
    raw.write_text(json.dumps(manifest))
    pin = seal(root, 'new')
    assert verify_seal(root, manifest, pin) == pin
    with pytest.raises(ValueError, match='SEAL_DIGEST_MISMATCH'):
        verify_seal(root, manifest, 'stale')
    with pytest.raises(ValueError, match='SEAL_IDENTITY_MISMATCH'):
        verify_seal(root, dict(run_id='other'), pin)
    raw.write_text(json.dumps(manifest, indent=2))
    assert invoke(root)['first_failure']['code'] == 'SEALED_EVIDENCE_CHANGED'
    (root/'foreign').symlink_to(tmp_path)
    with pytest.raises(ValueError, match='UNBOUND_EVIDENCE_LINK'):
        verify_seal(root, manifest, pin)


def test_seal_argument_cannot_publish_into_legacy_world(tmp_path):
    (tmp_path/'manifest.json').write_text('{}')
    for args in (['--seal-sha256', 'wrong'], ['--output', tmp_path/'verdict']):
        proc = subprocess.run([sys.executable, HERE/'accept_simulation.py', tmp_path, *args],
                              capture_output=True)
        assert proc.returncode != 0
        assert [p.name for p in tmp_path.iterdir()] == ['manifest.json']


def test_pinned_judge_always_leaves_sealed_world_untouched(tmp_path):
    from simulation_receipt import seal

    root = tmp_path/'world'
    root.mkdir()
    (root/'manifest.json').write_text(json.dumps(dict(run_id='ready')))
    pin = seal(root, 'ready')
    original = {path.name: path.read_bytes() for path in root.iterdir()}
    result = invoke(root, '--seal-sha256', pin)
    assert result['seal_sha256'] == pin
    assert original == {path.name: path.read_bytes() for path in root.iterdir()}
    output = tmp_path/'external.json'
    assert invoke(root, '--seal-sha256', pin, '--output', output) == result
    assert json.loads(output.read_bytes()) == result
    assert original == {path.name: path.read_bytes() for path in root.iterdir()}


@pytest.mark.skipif(not HISTORY, reason='requires archived NEWTON_HISTORY')
@pytest.mark.parametrize('case,code', [
    ('exposure', 'NEWTON_FRAME'), ('certificate', 'CERTIFICATE_CAPTURE'),
    ('map', 'FINAL_MAP'), ('physics', 'NEWTON_MISSING_EVIDENCE'),
    ('cleanup', 'TEARDOWN_FAILED'), ('residual', 'TEARDOWN_FAILED')])
def test_semantic_veto_on_unsealed_copy(tmp_path, case, code):
    root = tmp_path/'world'
    shutil.copytree(Path(HISTORY)/'19-architecture/eb438740/C3/world', root)
    if case == 'exposure':
        (root/'camera.jsonl').write_bytes(b'')
    elif case == 'certificate':
        index = root/'operation/prepare/boundaries.jsonl'
        rows = [json.loads(line) for line in index.read_text().splitlines()]
        response = next(r for r in rows if r['boundary'] == 'certification_response')
        response['sha256'] = '0'*64
        index.write_text(''.join(json.dumps(row)+'\n' for row in rows))
    elif case == 'map':
        path = root/'operation/driver/manifest.json'
        data = json.loads(path.read_bytes())
        data['completed_boxes'][0]['map_revision'] -= 1
        path.write_text(json.dumps(data))
    elif case == 'physics':
        (root/'contacts.bin').unlink()
    else:
        path = root/'manifest.json'
        data = json.loads(path.read_bytes())
        if case == 'cleanup':
            data['teardown_exit_code'] = 1
        else:
            data['residuals_after'] = ['leftover']
        path.write_text(json.dumps(data))
    output = tmp_path/'result.json'
    row = invoke(root, '--output', output)
    assert row == json.loads(output.read_bytes())
    assert row['exit_code'] == 1
    assert row['first_failure']['code'] == code


@pytest.mark.skipif(not HISTORY, reason='requires archived NEWTON_HISTORY')
@pytest.mark.parametrize('case,code', [('missing', 'REFUSAL_EVIDENCE_INCOMPLETE'),
                                       ('dispatch', 'REFUSAL_DISPATCHED'),
                                       ('vacuum', 'REFUSAL_DISPATCHED')])
def test_refusal_needs_proof_of_zero_dispatch(tmp_path, case, code):
    root = tmp_path/'world'
    source, = Path(HISTORY).glob('12/f48d1753*/dual17/world')
    shutil.copytree(source, root)
    if case == 'dispatch':
        (root/'operation/driver/0246_execute_retry_1_goal.cdr').touch()
    elif case == 'vacuum':
        (root/'vacuum.jsonl').write_text('{"request":"test"}\n')
    else:
        (root/'vacuum.jsonl').unlink()
    row = invoke(root)
    assert row['verdict'] == 'FAIL'
    assert row['first_failure']['code'] == code


@pytest.mark.skipif(not HISTORY, reason='requires archived NEWTON_HISTORY')
def test_collision_survives_cleanup_failure(tmp_path):
    source, = Path(HISTORY).glob('12/dd17f2ec*/dual25/world')
    shutil.copy(source/'failure.json', tmp_path)
    data = json.loads((source/'manifest.json').read_bytes())
    (tmp_path/'manifest.json').write_text(json.dumps(dict(data, teardown_exit_code=1)))
    row = invoke(tmp_path)
    assert row['first_failure']['code'] == 'HELD_PAYLOAD_COLLISION'
    assert row['secondary_failures'][0]['code'] == 'TEARDOWN_FAILED'
    assert row['raw_outcome'] == 'CLOCK_FAILED'


@pytest.mark.skipif(not HISTORY, reason='requires archived NEWTON_HISTORY')
def test_ready_cannot_move_joints_without_driver_goal(tmp_path):
    root = tmp_path/'world'
    shutil.copytree(Path(HISTORY)/'19-architecture/eb438740/R1/world', root)
    assert invoke(root)['mode'] == 'ready'
    trace = root/'steps.jsonl'
    rows = trace.read_bytes().splitlines()
    last = json.loads(rows[-1])
    last['q'][0] += .1
    rows[-1] = json.dumps(last).encode()
    trace.write_bytes(b'\n'.join(rows)+b'\n')
    assert invoke(root)['first_failure']['code'] == 'READY_MOTION'


@pytest.mark.parametrize("engine", ["mujoco", "isaaclab"])
def test_environment_receipt_rejects_wrong_solver_and_stale_step(engine, tmp_path):
    from accept_simulation import check_recording

    manifest = dict(engine=engine, revision="abc", capture_complete=True, exit_code=0, steps=1,
                    pid=42, release="fixture", dt_ms=5, box_count=1, size_source="measured")
    hello = dict(epoch=8, bridge=42, release="fixture", dt_ns=5000000, version="test")
    step = tmp_path / "steps.jsonl"
    step.write_text(json.dumps(dict(epoch=8, seq=1, sim_ns=5000000)))
    path = tmp_path / "hello.json"
    path.write_text(json.dumps(dict(hello, solver="SolverKamino")))
    with pytest.raises(ValueError, match="ENVIRONMENT_IDENTITY"):
        check_recording(tmp_path, manifest, "diagnostic")
    path.write_text(json.dumps(dict(hello, solver=engine)))
    check_recording(tmp_path, manifest, "diagnostic")
    step.write_text(json.dumps(dict(epoch=7, seq=1, sim_ns=5000000)))
    with pytest.raises(ValueError, match="STEP_SEQUENCE"):
        check_recording(tmp_path, manifest, "diagnostic")


@pytest.mark.parametrize("engine", ["mujoco", "isaaclab"])
def test_environment_sequence_tracks_active_row_and_generation(engine, tmp_path):
    from accept_simulation import check_recording

    manifest = dict(engine=engine, revision="abc", capture_complete=True, exit_code=0, steps=2,
                    pid=42, release="fixture", dt_ms=5, box_count=2, size_source="measured")
    hello = dict(epoch=8, bridge=42, release="fixture", dt_ns=5000000, version="test",
                 solver=engine, bodies=2)
    (tmp_path / "hello.json").write_text(json.dumps(hello))
    bodies = [[x, 0, 1, 0, 0, 0, 1] + [0] * 6 for x in (0, 1)]
    first, second = [dict(epoch=8, seq=i+1, sim_ns=(i+1)*5000000, bodies=bodies,
                          pose=b[:7], twist=b[7:],
                          arrival=dict(model_name=f"carryon_8_{2*i+1}", generation=2*i+1))
                     for i, b in enumerate(bodies)]

    def check(last):
        (tmp_path / "steps.jsonl").write_text(json.dumps(first) + "\n" + json.dumps(last))
        check_recording(tmp_path, manifest, "environment_execution")

    check(second)
    for change in [dict(bodies=bodies[:1]), dict(pose=first["pose"]),
                   dict(arrival=first["arrival"]), dict(arrival=dict(generation=5))]:
        with pytest.raises(ValueError, match="ENVIRONMENT_"):
            check({**second, **change})


def test_sealed_step_chunks_require_both_world_and_chunk_digests(tmp_path):
    from luggage_newton.assets import APPROVED_PACKAGE, SCHEMA
    from luggage_newton.step_trace import StepTraceWriter, step_trace_files
    from simulation_receipt import seal

    manifest = dict(run_id="fixture", engine="mujoco", revision="abc", asset_schema=SCHEMA,
                    newton_assets_sha256=APPROVED_PACKAGE, capture_complete=True, exit_code=0,
                    teardown_exit_code=0, residuals_after=[], start_authorized=False,
                    outcome="CLOCK_ONLY_COMPLETE", steps=251, pid=42, release="fixture",
                    dt_ms=5, box_count=1, size_source="measured")
    hello = dict(epoch=8, bridge=42, release="fixture", dt_ns=5000000, version="test",
                 solver="mujoco", assets_sha256=APPROVED_PACKAGE)
    (tmp_path/"manifest.json").write_text(json.dumps(manifest))
    (tmp_path/"hello.json").write_text(json.dumps(hello))
    with StepTraceWriter(tmp_path) as writer:
        for seq in range(1, 252):
            writer.write(dict(seq=seq, sim_ns=seq*5000000, epoch=8))
    seal(tmp_path, manifest["run_id"])
    assert invoke(tmp_path)["verdict"] == "PASS"
    chunk = tmp_path/step_trace_files(tmp_path)[-1]
    data = bytearray(chunk.read_bytes())
    data[-1] ^= 1
    chunk.write_bytes(data)
    assert invoke(tmp_path)["first_failure"]["code"] == "SEALED_EVIDENCE_CHANGED"
    seal(tmp_path, manifest["run_id"])
    assert invoke(tmp_path)["first_failure"]["code"] == "STEP_COMPRESSED_DIGEST"
