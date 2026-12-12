"""Every frozen single is restored as input only; no scoring or preparation call."""
import json
from pathlib import Path
import pytest
from luggage_decision_tools.frozen_inputs import restore_single,dump_input
from luggage_decision_tools.inputs import read_matrix
from luggage_decision_tools.evidence import read_cdr

ROOT = Path(__file__).resolve().parents[3]
MATRIX=ROOT/'docs/plans/PLANNING_CPP_JOINT_DECISION_MVP_INPUTS_20261211.json'
RESTORE=Path('/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_line1_diag_self_collision/20261211')


@pytest.mark.parametrize('unit',['inputs03_seed0','inputs03_seed1','inputs03_seed2','A2_seed0','B2_seed0'])
def test_m0_frozen_source_only_roundtrip(tmp_path,unit):
    matrix=read_matrix(MATRIX)
    fixture=restore_single(matrix,unit,replay_tools=ROOT/'scripts/production',restore_tools=RESTORE)
    record=dump_input(fixture,tmp_path/'input')
    manifest=json.loads((tmp_path/'input/manifest.json').read_text())
    for name,row in manifest['payload_inventory'].items():
        raw=read_cdr(tmp_path/'input',row)
        if name=='scene.cdr':assert raw==fixture['raw_scene']
        elif name=='prepare_request.cdr':assert raw==fixture['raw_request']
        elif name=='volume.states':assert raw==fixture['snapshot'].volume.states
        elif name=='contact.support':assert raw==fixture['context'].domain.support
    assert record['model_sha256']==fixture['provenance']['derived_model_sha256']
    assert len(record['start_joints'])==6
    assert fixture['snapshot'].surface.record()['ceiling_z_container']==2.01
    assert 'winner' not in manifest and 'trajectory' not in record
