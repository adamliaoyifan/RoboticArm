"""Production admission round trips and semantic corruption controls."""
import copy
import itertools
import json
import math
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

import numpy as np
import pytest

from luggage_planning.joint_operation.admission_replay import (
    AdmissionReplayStore, read_object, replay, replay_record,
)
from luggage_planning.joint_operation.placement_admission import BoundPlacementAdmission
from luggage_planning.placement_prior.contracts import Transform
from luggage_planning.planning_contract.attachment_geometry import freeze_geometry
from luggage_planning.planning_contract.payload_envelope import EnvelopeLimits
from test_placement_prior_requests import confirmed_grid, confirmed_volume

I=Transform((0.,0.,0.),(0.,0.,0.,1.))
ROOT=Path(__file__).resolve().parents[3]


def capture(tmp_path, *, heading=0, offset=.025, tilt=.02, center=(0.,0.,.35)):
    geometry=freeze_geometry((.2,.1,.2),(offset,0.,.1),
        (math.cos(tilt/2),0.,math.sin(tilt/2),0.),
        EnvelopeLimits(5.,(.1,.1,.1),(.003,.002),.005))
    target=Transform(center,(0.,0.,math.sin(heading*math.pi/4),math.cos(heading*math.pi/4)))
    store=AdmissionReplayStore(tmp_path,request_id='observed-fixture')
    gate=BoundPlacementAdmission(confirmed_grid(),confirmed_volume(),I,release_gap_m=.05,
        obstacle_margin_xyz=(.01,.02,.03),replay_store=store)
    result=gate(SimpleNamespace(predicted_attachment=geometry,world_from_settled_box=target,
        candidate_id='slot:concrete-grasp'))
    record=read_object(tmp_path,result['replay_sha256'])
    snapshot=read_object(tmp_path,record['snapshot_sha256'])
    return gate,geometry,target,result,record,snapshot,store


@pytest.mark.parametrize('heading,offset,tilt',itertools.product(range(4),(0.,.025),(0.,.02)))
@pytest.mark.parametrize('center',[(0.,0.,.35),(.4,0.,.35),(.6,0.,.35)])
def test_bound_and_selected_replay_exact_decision(tmp_path,heading,offset,tilt,center):
    _,geometry,target,result,record,snapshot,_=capture(tmp_path,heading=heading,
        offset=offset,tilt=tilt,center=center)
    assert replay(tmp_path,result['replay_sha256'])['parity'] is True
    # Independent owner composition checks phase and full rotation before the
    # selected-pose predicate. Rotated dimensions are not rotated a second time.
    expected_pos,expected_q=geometry.conservative_pose_at_box(
        (target.translation[0],target.translation[1],target.translation[2]+.05),target.quaternion_xyzw)
    from luggage_packing.placement_geometry import rotation
    assert np.allclose(record['inputs']['release_conservative_center_container'],expected_pos,atol=1e-12)
    assert np.allclose(record['inputs']['release_conservative_rotation_container'],rotation(expected_q),atol=1e-12)
    assert snapshot['confirmed_record']['geometry_hash']==result['admission_inputs']['geometry_hash']


@pytest.mark.parametrize('control,expected',[
    ('healthy','pass'),('missing_transform','not_evaluated'),('wrong_map','fail'),
    ('double_rotation','fail'),('release_settled_mixup','fail'),
])
def test_official_cli_controls(tmp_path,control,expected):
    _,_,_,result,record,snapshot,store=capture(tmp_path/'store',heading=1)
    if control=='missing_transform':
        del record['inputs']['box_from_conservative_rotation']
    elif control=='wrong_map':
        snapshot['confirmed_record']['map_revision']+=1
        record['snapshot_sha256']=store.put(snapshot)
    elif control=='double_rotation':
        axes=np.asarray(record['inputs']['release_conservative_rotation_container'])
        record['inputs']['release_conservative_rotation_container']=(axes@axes).tolist()
    elif control=='release_settled_mixup':
        record['inputs']['settled_box_pose_container']=copy.deepcopy(record['inputs']['release_box_pose_container'])
    identity=store.put(record)
    output=tmp_path/'result.json'
    process=subprocess.run([sys.executable,str(ROOT/'scripts/production/replay_placement_admission.py'),
        '--store',str(store.directory),'--sha256',identity,'--output',str(output)],
        capture_output=True,text=True)
    actual=json.loads(output.read_text())
    assert actual['status']==expected,(actual,process.stderr)
    assert process.returncode==(0 if expected=='pass' else 2)


def test_candidate_and_branch_ledgers_and_shared_snapshot(tmp_path):
    gate,geometry,target,result,_,_,store=capture(tmp_path)
    gate.check(geometry,target,branch_id='second-attempt')
    candidates=[json.loads(line) for line in (tmp_path/'candidates.jsonl').read_text().splitlines()]
    branches=[json.loads(line) for line in (tmp_path/'branches.jsonl').read_text().splitlines()]
    assert len(candidates)==1 and len(branches)==2
    assert branches[0]['branch_id']=='slot:concrete-grasp'
    assert branches[1]['branch_id']=='second-attempt'
    snapshots=[read_object(tmp_path,row['replay_sha256'])['snapshot_sha256'] for row in branches]
    assert snapshots[0]==snapshots[1]==result['admission_inputs']['snapshot_sha256']
    assert store.bytes_written==sum(p.stat().st_size for p in tmp_path.iterdir())


def test_capture_failure_is_not_silenced(tmp_path):
    store=AdmissionReplayStore(tmp_path,max_bytes=1)
    gate=BoundPlacementAdmission(confirmed_grid(),confirmed_volume(),I,release_gap_m=.05,replay_store=store)
    geometry=freeze_geometry((.2,.1,.2),(0.,0.,.1),(1.,0.,0.,0.),EnvelopeLimits(0.,(0.,0.,0.),(0.,0.),0.))
    with pytest.raises(RuntimeError,match='ADMISSION_REPLAY_BUDGET_EXHAUSTED'):
        gate.check(geometry,Transform((0.,0.,.35),(0.,0.,0.,1.)))


def test_nonhorizontal_rejection_is_replayable_and_parameters_are_not_mutable(tmp_path):
    gate,geometry,_,_,_,_,_=capture(tmp_path)
    target=Transform((0.,0.,.35),(math.sin(.02),0.,0.,math.cos(.02)))
    result=gate.check(geometry,target)
    assert result['reason']=='nonhorizontal_placement_target'
    assert replay(tmp_path,result['replay_sha256'])['parity'] is True
    result['admission_inputs']['solver_params']['min_support_ratio']=0.
    assert gate._admission.cfg['min_support_ratio']==.6


def test_tampered_compressed_object_fails_hash_check(tmp_path):
    _,_,_,result,_,_,_=capture(tmp_path)
    import gzip
    path=tmp_path/(result['replay_sha256']+'.json.gz')
    path.write_bytes(gzip.compress(b'{}'))
    with pytest.raises(ValueError,match='CONTENT_MISMATCH'):
        replay(tmp_path,result['replay_sha256'])
