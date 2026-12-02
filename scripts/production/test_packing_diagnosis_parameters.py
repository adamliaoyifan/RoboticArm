"""Actual CLI refusals and archived configuration inputs for offline replay."""
import json
from pathlib import Path
import subprocess
import sys

import pytest

from packing_diagnosis.recorded_parameters import (
    DiagnosticInputError, archived_configuration, checked_release_gap, collision_policy,
)

SCRIPTS=Path(__file__).parent


@pytest.mark.parametrize('damage,reason', [
    ('missing_launch','RECORDED_LAUNCH_UNAVAILABLE'),
    ('malformed_launch','RECORDED_LAUNCH_UNAVAILABLE'),
    ('missing_policy','RECORDED_COLLISION_POLICY_MISSING'),
    ('null_policy','RECORDED_COLLISION_POLICY_MISSING'),
    ('missing_xy','RECORDED_COLLISION_POLICY_MISSING'),
    ('missing_z','RECORDED_COLLISION_POLICY_MISSING'),
    ('negative','RECORDED_COLLISION_POLICY_INVALID'),
    ('nan','RECORDED_COLLISION_POLICY_INVALID'),
    ('infinite','RECORDED_COLLISION_POLICY_INVALID'),
    ('boolean','RECORDED_COLLISION_POLICY_INVALID'),
    ('string','RECORDED_COLLISION_POLICY_INVALID'),
    ('valid_policy_missing_archive','RECORDED_SOURCE_ARCHIVE_MISSING'),
])
def test_official_packing_cli_never_fills_missing_runtime_policy(tmp_path,damage,reason):
    run=tmp_path/'run';(run/'runtime').mkdir(parents=True)
    policy=dict(collision_margin_m=.02,vertical_collision_margin_m=0.)
    launch=dict(collision_policy=policy)
    if damage=='missing_policy':del launch['collision_policy']
    elif damage=='null_policy':launch['collision_policy']=None
    elif damage=='missing_xy':del policy['collision_margin_m']
    elif damage=='missing_z':del policy['vertical_collision_margin_m']
    elif damage in ('negative','nan','infinite','boolean','string'):
        policy['collision_margin_m']=dict(negative=-.01,nan=float('nan'),
            infinite=float('inf'),boolean=True,string='.02')[damage]
    path=run/'runtime/launch.json'
    path.write_text('{bad' if damage=='malformed_launch' else json.dumps(launch))
    if damage=='missing_launch':path.unlink()
    output=tmp_path/'result.json'
    command=[sys.executable,str(SCRIPTS/'diagnose_packing.py'),'--run',str(run),
        '--output',str(tmp_path/'analysis'),'--archive-dir',str(tmp_path/'archive'),
        '--result-json',str(output)]
    process=subprocess.run(command,capture_output=True,text=True,timeout=10)
    (tmp_path/'command.json').write_text(json.dumps(dict(argv=command,
        exit_code=process.returncode,stdout=process.stdout,stderr=process.stderr)))
    result=json.loads(output.read_text())
    assert process.returncode==2,process.stderr
    assert result['verdict']=='not_evaluated' and result['reason']==reason
    assert result['matched_cases']==0


@pytest.mark.parametrize('xy,z',[(.02,0.),(.031,.004)])
def test_recorded_policy_preserves_actual_values(tmp_path,xy,z):
    (tmp_path/'runtime').mkdir()
    value=dict(collision_margin_m=xy,vertical_collision_margin_m=z)
    (tmp_path/'runtime/launch.json').write_text(json.dumps(dict(collision_policy=value)))
    assert collision_policy(tmp_path)==value


@pytest.mark.parametrize('damage',['healthy','external_same_basename','missing_archive'])
def test_configuration_uses_declared_share_and_frozen_bytes(tmp_path,damage):
    run=tmp_path/'run';(run/'runtime').mkdir(parents=True)
    archive=tmp_path/'archive';frozen=archive/'src/luggage_description/config/active.yaml'
    frozen.parent.mkdir(parents=True);frozen.write_text('frozen: true\n')
    share=tmp_path/'nonexistent_install/share/luggage_description'
    configured=share/'config/active.yaml'
    if damage=='external_same_basename':configured=tmp_path/'other/config/active.yaml'
    if damage=='missing_archive':frozen.unlink()
    (run/'runtime/launch.json').write_text(json.dumps(dict(
        resolved=dict(scene_tf_config=str(configured)),
        package_shares=dict(luggage_description=str(share)))))
    if damage=='healthy':
        assert archived_configuration(run,archive,package='luggage_description',
            parameter='scene_tf_config')==frozen
    else:
        with pytest.raises(DiagnosticInputError,match='RECORDED_CONFIGURATION_UNARCHIVED'):
            archived_configuration(run,archive,package='luggage_description',parameter='scene_tf_config')


def test_release_gap_cannot_replace_a_different_recorded_height():
    assert checked_release_gap([dict(release_gap_m=.05)],.05)==.05
    with pytest.raises(DiagnosticInputError,match='RECORDED_RELEASE_GAP_MISMATCH'):
        checked_release_gap([dict(release_gap_m=.04)],.05)
