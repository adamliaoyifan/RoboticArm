"""V0 vertical evidence audit against the archived two-box cases.

Exercises scripts/production/verify_vertical.py as the plan's V0 entry:
the archived TWO_BOX_PASS case must pass, the frozen 1/2 trial12 case must
report its prepare refusal honestly, and each plan-listed tamper (cut
sixth leg, forged digest, deleted second box, reused old map, forged
PLAN_READY) must fail without ever yielding a dual-box pass. Cases are
used through a symlink overlay, so the archived evidence is never
modified.
"""
import gzip
import json
import os
from pathlib import Path
import subprocess

import pytest



REPO = Path(__file__).resolve().parents[1]
SCRIPT = REPO/'scripts/production/verify_vertical.py'
MAIN_WS = Path(os.environ.get('ELFIN_MAIN_WORKSPACE', '/home/adamliao/work/elfin_humble_ws'))
EVIDENCE = Path(os.environ.get('ELFIN_LIVE_DECISION_EVIDENCE',
                               MAIN_WS/'docs/status/evidence/live_decision'))
BASELINE = EVIDENCE/'swarm-65c0e5b6/cases/baseline'
TRIAL12 = EVIDENCE/'repair-65c0e5b6/cases/trial12'

pytestmark = pytest.mark.skipif(not (BASELINE.is_dir() and TRIAL12.is_dir()),
                                reason='archived live_decision evidence not present')


@pytest.fixture(scope='session')
def pyenv():
    """Python environment for the audit: ROS Humble, main install, worktree source first."""
    source = ':'.join(str(REPO/p) for p in ('src/luggage_decision_core/python', 'src/luggage_planning',
                                            'src/luggage_description', 'src/luggage_mapping'))
    override = os.environ.get('ELFIN_VERTICAL_TEST_PYTHONPATH')
    if override is not None:
        return dict(os.environ, PYTHONPATH=source+':'+override, PYTHONDONTWRITEBYTECODE='1')
    dump = ("source /opt/ros/humble/setup.bash && source "
            + str(MAIN_WS/'install/local_setup.bash')
            + " && python3 -c \"import json,os;"
            "print(json.dumps({k:os.environ.get(k,'') for k in "
            "('PYTHONPATH','LD_LIBRARY_PATH','AMENT_PREFIX_PATH')}))\"")
    proc = subprocess.run(['bash', '-c', dump], capture_output=True, text=True, check=True)
    captured = json.loads(proc.stdout)
    env = dict(os.environ, PYTHONPATH=source+':'+captured['PYTHONPATH'],
               LD_LIBRARY_PATH=captured['LD_LIBRARY_PATH'],
               AMENT_PREFIX_PATH=captured['AMENT_PREFIX_PATH'],
               PYTHONDONTWRITEBYTECODE='1')
    return env


def run_audit(env, case, out):
    return subprocess.run(['/usr/bin/python3', '-B', str(SCRIPT), '--case', str(case),
                           '--expect-boxes', '2', '--output', str(out)],
                          env=env, capture_output=True, text=True, timeout=900)


def overlay(source, root, edits):
    """Materialize `source` under `root` as a symlink tree with `edits` applied.

    edits maps a case-relative path to replacement file text, or None to
    omit the file. The archived case itself is never written.
    """
    def walk(src, dst, sub):
        for entry in src.iterdir():
            target = dst/entry.name
            if entry.name not in sub:
                target.symlink_to(entry)
            elif sub[entry.name] is None:
                continue
            elif isinstance(sub[entry.name], dict):
                target.mkdir()
                walk(entry, target, sub[entry.name])
            else:
                target.write_text(sub[entry.name])
    case = root/'case'
    case.mkdir(parents=True)
    walk(Path(source), case, edits)
    return case


def edit_json(path, mutate):
    data = json.loads(path.read_bytes())
    mutate(data)
    return json.dumps(data)


def prepare_folder(case, instance):
    for folder in (case/'runtime/prepare/cpp').iterdir():
        input_json = folder/'input.json'
        if input_json.is_file() and json.loads(input_json.read_bytes())['boxes'][0]['id'] == instance:
            return folder
    raise AssertionError(f'no prepare folder for {instance}')


def execution_folder(case, plan_prefix):
    folders = list((case/'runtime/execution').glob('*_'+plan_prefix))
    assert len(folders) == 1, folders
    return folders[0]


def test_baseline_two_box_pass(pyenv, tmp_path):
    out = tmp_path/'g-audit.json'
    proc = run_audit(pyenv, BASELINE, out)
    assert proc.returncode == 0, proc.stdout + proc.stderr
    report = json.loads(out.read_text())
    assert report['verdict'] == 'TWO_BOX_PASS'
    assert report['completed'] == 2 and report['cycles'] == 2
    assert not report['reasons'] and not report['blocked']
    assert len({box['instance'] for box in report['boxes']}) == 2
    for box in report['boxes']:
        assert box['status'] == 'FULL_CYCLE_CONFIRMED'
        assert all(stage['ok'] for stage in box['stages'].values())
        assert box['certificate']['samples'] > 0
        for name in box['certificate']['files']:
            assert (BASELINE/'runtime/prepare'/name).is_file()
    first, second = report['boxes']
    assert second['revision'] >= first['final_revision']
    assert second['prior_cargo'] == {first['cargo_id']: first['cargo_digest']}


def test_trial12_reports_one_of_two(pyenv, tmp_path):
    out = tmp_path/'trial12-audit.json'
    proc = run_audit(pyenv, TRIAL12, out)
    assert proc.returncode != 0
    report = json.loads(out.read_text())
    assert report['verdict'] == 'INCOMPLETE'
    assert report['completed'] == 1 and report['cycles'] == 2
    first, second = report['boxes']
    assert first['status'] == 'FULL_CYCLE_CONFIRMED'
    assert all(stage['ok'] for stage in first['stages'].values())
    assert first['certificate']['samples'] > 0
    assert second['status'] == 'PREPARE_REFUSED'
    assert second['blocked'] == dict(stage='draft', reason='SEARCH_DEADLINE')
    # The frozen record holds 216 refused attempts over four placements; the
    # count is reported, never treated as a rerun constant.
    assert second['attempts']['total'] == 216
    assert second['attempts']['candidates'] == 4
    assert second['stages']['native']['reason'] == 'NOT_VERIFIED'


def test_missing_archives_block(pyenv, tmp_path):
    out = tmp_path/'blocked-audit.json'
    proc = run_audit(pyenv, tmp_path, out)
    assert proc.returncode == 2, proc.stdout + proc.stderr
    report = json.loads(out.read_text())
    assert report['verdict'] == 'BLOCKED'
    assert report['reasons'] and 'MISSING_ARCHIVE' in report['reasons'][0]


def test_cut_sixth_leg_is_rejected(pyenv, tmp_path):
    folder = execution_folder(BASELINE, '7bc78ad5191086bf')
    victim = None
    for path in sorted(folder.glob('*_strict_motion_outcome.json.gz')):
        if json.loads(gzip.decompress(path.read_bytes()))['index'] == 5:
            victim = path.name
    assert victim, 'no sixth-leg outcome event archived'
    case = overlay(BASELINE, tmp_path,
                   {'runtime': {'execution': {folder.name: {victim: None}}}})
    out = tmp_path/'audit.json'
    proc = run_audit(pyenv, case, out)
    assert proc.returncode != 0
    report = json.loads(out.read_text())
    assert report['verdict'] == 'FAILED'
    assert 'box1:MOTION' in report['reasons']


def test_tampered_driver_digest_is_rejected(pyenv, tmp_path):
    def mutate(manifest):
        for record in manifest['records']:
            if record['file'] == '0196_prepare_request.cdr':
                record['sha256'] = '0'*64
    manifest = edit_json(BASELINE/'driver/manifest.json', mutate)
    case = overlay(BASELINE, tmp_path, {'driver': {'manifest.json': manifest}})
    out = tmp_path/'audit.json'
    proc = run_audit(pyenv, case, out)
    assert proc.returncode != 0
    report = json.loads(out.read_text())
    assert report['verdict'] == 'FAILED'
    assert 'box1:CDR_DIGEST_prepare_request' in report['reasons']


def test_deleted_second_box_is_rejected(pyenv, tmp_path):
    removed = {'0303_prepare_request.cdr', '0304_prepare_response.cdr',
               '0308_execute_goal.cdr', '0310_execute_result.cdr'}

    def mutate(manifest):
        manifest['cycles'] = manifest['cycles'][:1]
        manifest['completed_boxes'] = manifest['completed_boxes'][:1]
        manifest['stages'] = [s for s in manifest['stages'] if not s['stage'].startswith('box2')]
        manifest['records'] = [r for r in manifest['records'] if r['file'] not in removed]
    driver_edits = {name: None for name in removed}
    driver_edits['manifest.json'] = edit_json(BASELINE/'driver/manifest.json', mutate)
    case = overlay(BASELINE, tmp_path, {'driver': driver_edits})
    out = tmp_path/'audit.json'
    proc = run_audit(pyenv, case, out)
    assert proc.returncode != 0
    report = json.loads(out.read_text())
    assert report['verdict'] != 'TWO_BOX_PASS'
    assert report['verdict'] == 'FAILED'
    assert 'OUTCOME_MISMATCH' in report['reasons']


def test_reused_old_map_is_rejected(pyenv, tmp_path):
    folder = prepare_folder(BASELINE, 'pickup_box_0002_carryon')

    def mutate(identity):
        identity['source']['map_revision'] = 0
    case = overlay(BASELINE, tmp_path,
                   {'runtime': {'prepare': {'cpp': {folder.name:
                                                    {'identity.json': edit_json(folder/'identity.json', mutate)}}}}})
    out = tmp_path/'audit.json'
    proc = run_audit(pyenv, case, out)
    assert proc.returncode != 0
    report = json.loads(out.read_text())
    assert report['verdict'] == 'FAILED'
    assert 'box2:WORLD_BINDING' in report['reasons']


def test_forged_plan_ready_is_rejected(pyenv, tmp_path):
    folder = prepare_folder(TRIAL12, 'pickup_box_0002_carryon')

    def mutate(result):
        result['complete'] = True
    case = overlay(TRIAL12, tmp_path,
                   {'runtime': {'prepare': {'cpp': {folder.name:
                                                    {'result.json': edit_json(folder/'result.json', mutate)}}}}})
    out = tmp_path/'audit.json'
    proc = run_audit(pyenv, case, out)
    assert proc.returncode != 0
    report = json.loads(out.read_text())
    assert report['verdict'] == 'FAILED'
    assert 'box2:PREPARE_RESULT_MISMATCH' in report['reasons']
