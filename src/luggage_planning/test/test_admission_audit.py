"""Executable replay controls and finite-domain completeness, with real CLI exits."""
import copy
import json
import os
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest

from test_admission_replay import capture, ROOT
from luggage_planning.joint_operation.admission_replay import read_object
from luggage_planning.joint_operation.admission_audit import read_domain, run_audit


@pytest.mark.parametrize('control,expected,rule', [
    ('healthy','pass',None), ('wall','pass','outside_hull'),
    ('unknown','pass','volume_unknown'), ('occupied','pass','volume_occupied'),
    ('wrong_map','fail','REPLAY_MAP_IDENTITY_MISMATCH'),
    ('missing_transform','not_evaluated','box_from_conservative_rotation'),
    ('double_rotation','fail','REPLAY_TRANSFORM_OR_PHASE_MISMATCH'),
    ('release_settled_mixup','fail','REPLAY_TRANSFORM_OR_PHASE_MISMATCH'),
])
def test_replay_control_cli(tmp_path,control,expected,rule):
    root = Path(os.environ['ADMISSION_CONTROL_EVIDENCE_DIR'])/control if os.environ.get('ADMISSION_CONTROL_EVIDENCE_DIR') else tmp_path
    root.mkdir(parents=True,exist_ok=True)
    _,_,_,_,record,snapshot,store = capture(root/'store',heading=1,
        center=(.6,0.,.35) if control=='wall' else (0.,0.,.35))
    if control in ('unknown','occupied'):
        state = 0 if control=='unknown' else 2
        # A volume-only negative isolates this gate after a measured floor
        # support fixture. It is not a claim of a coherent sensed deployment.
        snapshot['volume']['states'] = bytes([state])*len(snapshot['volume']['states'])
        identity = store.put(snapshot)
        record['snapshot_sha256'] = record['inputs']['snapshot_sha256'] = identity
        record['expected'] = dict(accepted=False,reason='volume_unknown' if state==0 else 'volume_occupied')
    elif control=='wrong_map':
        record['inputs']['map_revision'] += 1
    elif control=='missing_transform':
        del record['inputs']['box_from_conservative_rotation']
    elif control=='double_rotation':
        axes = np.asarray(record['inputs']['release_conservative_rotation_container'])
        record['inputs']['release_conservative_rotation_container'] = (axes@axes).tolist()
    elif control=='release_settled_mixup':
        record['inputs']['settled_box_pose_container'] = copy.deepcopy(record['inputs']['release_box_pose_container'])
    identity = store.put(record)
    output = root/'result.json'
    argv=[sys.executable,str(ROOT/'scripts/production/replay_placement_admission.py'),
          '--store',str(store.directory),'--sha256',identity,'--output',str(output)]
    process=subprocess.run(argv,capture_output=True,text=True)
    (root/'execution.json').write_text(json.dumps(dict(argv=argv,exit=process.returncode,
        stdout=process.stdout,stderr=process.stderr),indent=2)+'\n')
    result=json.loads(output.read_text())
    assert result['status']==expected, result
    assert process.returncode==(0 if expected=='pass' else 2),result
    if rule:
        assert rule in str(result.get('reason') or result.get('error') or result.get('missing')),result
    if control=='healthy':
        assert result['accepted'] is True


def domain_fixture(tmp_path,points):
    _,_,_,_,record,_,store=capture(tmp_path/'store')
    identity=store.put(record)
    path=tmp_path/'domain.json'
    path.write_text(json.dumps(dict(schema='measured_admission_domain_v1',
        snapshot_sha256=record['snapshot_sha256'],binding_records=[identity],points_xy=points)))
    return store,path


def test_full_precision_keys_and_partial_cursor_are_not_complete(tmp_path):
    points=[[0.,0.],[1e-12,0.],[.6,0.]]
    store,path=domain_fixture(tmp_path,points)
    code,summary=run_audit(store.directory,path,tmp_path/'full',max_calls=3)
    assert code==0 and summary['complete'] and summary['calls']==3
    assert summary['accepted']==2
    values=np.load(tmp_path/'full/verdicts.npz')['codes']
    assert values.shape==(3,1) and np.count_nonzero(values==65535)==0
    code,summary=run_audit(store.directory,path,tmp_path/'partial',max_calls=2)
    assert code==3 and not summary['complete'] and summary['unattempted']==1
    assert np.load(tmp_path/'partial/verdicts.npz')['codes'][2,0]==65535


def test_duplicate_exact_points_refuse_instead_of_silently_merging(tmp_path):
    _,path=domain_fixture(tmp_path,[[0.,0.],[0.,0.]])
    with pytest.raises(ValueError,match='DUPLICATE_EXACT_DOMAIN_POINT'):
        read_domain(path)


@pytest.mark.parametrize('point', [['0', 0], [True, 0], [float('inf'), 0], [0]])
def test_malformed_points_are_not_coerced_into_geometry(tmp_path, point):
    _, path = domain_fixture(tmp_path, [point])
    with pytest.raises(ValueError, match='FINITE_XY_PAIR_REQUIRED'):
        read_domain(path)


def test_predicate_exception_is_counted_and_keeps_exact_pair(tmp_path, monkeypatch):
    from luggage_packing.selected_pose_admission import SelectedPoseAdmission
    store, path = domain_fixture(tmp_path, [[1e-12, 0.]])
    def broken(*args):
        raise RuntimeError('CONTROL_NATIVE_FAILURE')
    monkeypatch.setattr(SelectedPoseAdmission, 'pose_verdict', broken)
    with pytest.raises(RuntimeError, match='CONTROL_NATIVE_FAILURE'):
        run_audit(store.directory, path, tmp_path/'failed', max_calls=1)
    result = json.loads((tmp_path/'failed/summary.json').read_text())
    assert result['calls'] == 1 and result['recorded_pairs'] == 0
    assert result['failure']['pair']['center'][:2] == [1e-12, 0.]
    assert not result['complete'] and result['accepted'] == 0


def test_mixed_snapshot_and_duplicate_binding_cannot_pass(tmp_path):
    store,path=domain_fixture(tmp_path,[[0.,0.]])
    data=json.loads(path.read_text());data['binding_records']*=2;path.write_text(json.dumps(data))
    with pytest.raises(ValueError,match='DUPLICATE_ADMISSION_BINDING'):
        run_audit(store.directory,path,tmp_path/'duplicate',max_calls=3)
    data['snapshot_sha256']=store.put(dict(read_object(store.directory,data['snapshot_sha256']),sentinel=1))
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError,match='AUDIT_SNAPSHOT_MISMATCH'):
        run_audit(store.directory,path,tmp_path/'mixed',max_calls=3)


@pytest.mark.parametrize('budget,code,status', [(2,0,'pass'), (1,3,'incomplete'), (0,2,'fail')])
def test_audit_cli_reports_healthy_partial_and_invalid_budgets(tmp_path, budget, code, status):
    # The installed package must contain the new module: this is deliberately
    # exercised after the production build rather than faking CLI imports.
    store, path = domain_fixture(tmp_path, [[0.,0.], [1e-12,0.]])
    argv = [sys.executable, str(ROOT/'scripts/production/audit_placement_admission.py'),
            '--store', str(store.directory), '--domain', str(path),
            '--output', str(tmp_path/'out'), '--max-calls', str(budget)]
    process = subprocess.run(argv, capture_output=True, text=True)
    assert process.returncode == code, process.stderr
    report = json.loads(process.stdout)
    assert report['status'] == status
    if budget == 1:
        assert report['reason'] == 'CALL_BUDGET_EXHAUSTED'
        assert report['recorded_pairs'] == 1 and report['unattempted'] == 1
