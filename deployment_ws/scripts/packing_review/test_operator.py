"""Exercise read-only confirmation and the typed preview artifact, without hardware."""
from hashlib import sha256
import os
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

import pytest

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path[:0] = [str(HERE), str(ROOT/'scripts/production'), str(ROOT/'src/luggage_planning/test'),
                str(ROOT/'src/luggage_planning/scripts')]

from operator_session import require_input, review_record
from report import handoff, SITE


@pytest.mark.parametrize('given', ['LOAD-2-abc', 'LOAD-1-previous', '', 'yes'])
def test_wrong_box_cancel_and_stale_input(given):
    read, write = os.pipe()
    with os.fdopen(read) as stream:
        os.write(write, (given+'\n').encode())
        os.close(write)
        with pytest.raises(ValueError):
            require_input(stream, 'LOAD-1-abc', lambda: None, 1)


def test_no_execution_command():
    result = subprocess.run([HERE.parent/'packing.sh', 'execute'], capture_output=True)
    assert result.returncode == 2


def test_stack_handoff_bound_to_trajectory(tmp_path, monkeypatch):
    from manual_handoff import Session
    from test_manual_handoff import fixture_ports, control, REGION, synthetic_snapshot
    from luggage_planning.joint_operation.contracts import OPERATION_JOINTS
    snapshot = synthetic_snapshot('flat')
    args = SimpleNamespace(out=tmp_path, service_timeout_s=2., max_age_ms=500, region=REGION,
                           placement_mode='stack', stationary_tolerance_rad=.001, candidate_limit=8,
                           prepare_budget_s=5., scene_sha256=sha256(SITE.read_bytes()).hexdigest())
    ports = fixture_ports(snapshot, args, monkeypatch)
    session = Session(ports, args)
    session.command(dict(control(), challenge_id=session.challenge))
    model = SimpleNamespace(names=OPERATION_JOINTS, state=lambda q: q)
    receipt, _, height, frames, poses = handoff(session.scan.preview, SITE, model)
    assert len(poses['offset']) == len(poses['settled']) == 3
    import numpy as np
    for corners, center, size in [('sourceCorners', 'target', 'measured'),
                                  ('destinationCorners', 'settled', 'measured')]:
        vertices = np.array(poses[corners])
        np.testing.assert_allclose(vertices.mean(axis=0), poses[center], atol=1e-10)
        np.testing.assert_allclose(np.linalg.norm(vertices[[1, 2, 4]]-vertices[0], axis=1), poses[size])
    assert len(poses['boundCorners']) == 8
    assert height.shape == snapshot.volume.dimensions_xyz[1::-1]
    assert {frame['phase'] for frame in frames} == {'pick', 'carry', 'retreat'}
    assert all(len(frame['pose']) == 6 for frame in frames)
    assert ports.calls == ['/joint_operation/prepare', '/joint_operation/check_prepared']
    row = review_record(receipt, 2)
    assert row['box'] == 2 and not row['authorized'] and row['execute_requests'] == 0
    assert row['plan_digest'] == receipt['plan_digest']
    (session.scan.preview/'prepared.cdr').write_bytes(b'changed')
    with pytest.raises(ValueError, match='PREVIEW_ARTIFACT_CHANGED'):
        handoff(session.scan.preview, SITE, model)


@pytest.mark.parametrize('mismatch', ['none', 'revision', 'confirm', 'heartbeat'])
def test_static_study_never_produces_live_handoff(tmp_path, monkeypatch, mismatch):
    from manual_handoff import Session
    from test_manual_handoff import fixture_ports, control, REGION, synthetic_snapshot
    from luggage_planning.joint_operation.contracts import OPERATION_JOINTS
    from static_preview import study
    from report import plan_view
    snapshot = synthetic_snapshot('flat')
    args = SimpleNamespace(out=tmp_path, service_timeout_s=2., max_age_ms=500, region=REGION,
                           placement_mode='stack', stationary_tolerance_rad=.001, candidate_limit=8,
                           prepare_budget_s=5., scene_sha256=sha256(SITE.read_bytes()).hexdigest())
    ports = fixture_ports(snapshot, args, monkeypatch)
    session = Session(ports, args)
    source = snapshot.source
    row = ports.receipts[0]
    row.hit_keys = 0
    row.identity.map_revision = source.map_revision
    if mismatch == 'heartbeat':
        ports.receipts.clear()
    baseline = dict(checkpoint_sha256='prescan', identity=dict(
        map_revision=source.map_revision+int(mismatch == 'revision'),
        observed_revision=source.observed_revision-1, last_integrated_stamp_ns=source.last_integrated_stamp_ns-1,
        geometry_hash=source.geometry_hash, config_digest=source.config_digest))
    confirm = dict(control(), challenge_id=session.challenge, static_confirmed=mismatch != 'confirm')
    if mismatch != 'none':
        with pytest.raises(ValueError):
            study(session, baseline, confirm, (0.,)*6)
        assert not ports.calls
        return
    dest, receipt, captured = study(session, baseline, confirm, (0.,)*6)
    assert receipt['status'] == 'STATIC_STUDY_ONLY' and not receipt['authorized']
    assert not (dest/'integration.cdr').exists() and not (dest/'receipt.json').exists()
    model = SimpleNamespace(names=OPERATION_JOINTS, state=lambda q: q)
    assert plan_view(dest, SITE, model, receipt, captured)[3]
    assert ports.calls == ['/joint_operation/prepare', '/joint_operation/check_prepared']


def test_preview_with_foreign_planning_overlay(tmp_path):
    foreign = tmp_path/'luggage_planning'
    foreign.mkdir()
    (foreign/'__init__.py').write_text('')
    # Simulate sourcing this workspace first, then a workspace without deploy.
    result = subprocess.run(['bash', '-c',
        'source scripts/setup/env.sh >/dev/null && export PYTHONPATH="$1:$PYTHONPATH" && '
        'exec deployment_ws/scripts/packing.sh preview 1 --help', 'overlay-test', str(tmp_path)],
        cwd=ROOT, capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    assert '--static-prescan' in result.stdout and '--prepare-budget-s' in result.stdout


def test_preview_reports_empty_shell_variables():
    result = subprocess.run([HERE.parent/'packing.sh', 'preview', '1', '--static-prescan', '',
                             '--target', '', '', '0', '1', '1', '1'], capture_output=True, text=True)
    assert result.returncode == 2
    assert '--static-prescan' in result.stderr and '--target' in result.stderr


@pytest.mark.parametrize('case', ['valid', 'cancel', 'bounds', 'empty', 'limits', 'unknown', 'nan', 'bool'])
def test_guided_static_inputs(tmp_path, monkeypatch, case):
    import yaml
    from guided import collect, settings
    from manual_handoff import arguments
    info = dict(folder=tmp_path/'saved', run=tmp_path/'run', shape=(149,197,159),
                scene='a'*64, calibration='b'*64)
    data = dict(operator_id=7, target=[1,2,3,4,5,6], stationary_window_ms=300,
                stationary_tolerance_rad=.002, max_age_ms=1000, prepare_budget_s=12,
                service_timeout_s=18, candidate_limit=4)
    data.update({'bounds': dict(target=[1,2,3,150,5,6]), 'empty': dict(operator_id=''),
                 'limits': dict(max_age_ms=299), 'unknown': dict(unused=1),
                 'nan': dict(prepare_budget_s=float('nan')), 'bool': dict(candidate_limit=True)}.get(case, {}))
    path = tmp_path/'custom.yaml'
    path.write_text(yaml.safe_dump(data))
    replies = iter(['no' if case=='cancel' else 'MATCH'])
    if case != 'valid':
        with pytest.raises(ValueError):
            collect(info, '1', settings(path), lambda _: next(replies))
        return
    argv = collect(info, '1', settings(path), lambda _: next(replies))
    assert argv[:3] == ['1', '--static-prescan', str(info['folder'])]
    monkeypatch.setattr(sys, 'argv', ['manual_handoff', *argv[3:], '--placement-mode', 'stack'])
    args = arguments()
    assert args.run_dir == info['run'] and args.region == [[1,2,3],[4,5,6]]
    assert args.scene_sha256 == info['scene'] and args.calibration_sha256 == info['calibration']
    assert args.operator_id == '7' and args.stationary_window_ms == 300
    assert args.stationary_tolerance_rad == .002 and args.max_age_ms == 1000
    assert args.prepare_budget_s == 12 and args.service_timeout_s == 18 and args.candidate_limit == 4
    assert not args.out.exists()


def test_packing_native_types_ignore_shadow_library(tmp_path):
    # A stale library ahead of an already sourced workspace survives colcon
    # deduplication. Exercise real serialization without a running graph.
    (tmp_path/'libluggage_msgs__rosidl_generator_py.so').write_bytes(b'wrong ABI')
    command = """
        set -e
        repo="$PWD"
        here="$repo/deployment_ws/scripts"
        source scripts/setup/env.sh >/dev/null
        export LD_LIBRARY_PATH="$1:$LD_LIBRARY_PATH"
        source "$here/packing_review/environment.bash"
        /usr/bin/python3 -B - <<'PY'
from rclpy.serialization import serialize_message, deserialize_message
from luggage_msgs.msg import SuctionTopDomainV2
from luggage_msgs.srv import RefineSnapshotToolTargetV2
for cls in (SuctionTopDomainV2, RefineSnapshotToolTargetV2.Request):
    assert isinstance(deserialize_message(serialize_message(cls()), cls), cls)
PY
    """
    result = subprocess.run(['bash', '-c', command, 'mixed-env', str(tmp_path)], cwd=ROOT,
                            text=True, capture_output=True)
    assert result.returncode == 0, result.stderr


@pytest.mark.parametrize('success,count,reason', [
    (False, 0, 'DETECT_COMPONENT_COVERAGE_LOW'),
    (False, 1, 'DETECT_NO_SEALABLE_PATCH'),
    (True, 2, 'count=2'),
    (True, 1, 'height_valid=False'),
])
def test_detection_refusal_keeps_service_evidence(success, count, reason):
    from luggage_msgs.srv import DetectLuggage
    from luggage_msgs.msg import DetectedLuggage
    from luggage_planning.deploy.manual_preview import PreviewPorts
    from rclpy.serialization import deserialize_message
    result = DetectLuggage.Response(success=success, message=reason if not success else 'estimate',
                                    luggage=[DetectedLuggage() for _ in range(count)])
    ports = SimpleNamespace(rpc=lambda *_:result)
    files = {}
    with pytest.raises(ValueError, match=reason):
        PreviewPorts.measured_box(ports, SimpleNamespace(opened_ns=0), 0., files)
    assert deserialize_message(files['detection.cdr'], DetectLuggage.Response).message == result.message
    assert reason.encode() in files['detection.json'] or success


def test_coarse_guided_uses_live_map_and_explicit_first_review(tmp_path):
    from guided import preview_options
    info = dict(folder=tmp_path, profile='a'*64)
    assert preview_options(info, '1', None) == ['--prescan', str(tmp_path)]
    with pytest.raises(ValueError, match='previous-review'):
        preview_options(info, '2', None)
    assert preview_options(info, '2', tmp_path/'first') == [
        '--prescan', str(tmp_path), '--previous-review', str(tmp_path/'first')]
    info['profile'] = None
    assert preview_options(info, '2', None) == ['--static-prescan', str(tmp_path)]
    with pytest.raises(ValueError, match='previous-review'):
        preview_options(info, '2', tmp_path/'first')
