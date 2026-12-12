"""A missing core reply must leave the complete replay input durable."""
from contextlib import contextmanager
import json
from pathlib import Path
import pytest
from luggage_decision_tools import decision_rehearsal
from luggage_decision_tools.evidence import read_cdr
from luggage_decision_tools.inputs import read_matrix

ROOT=Path('/tmp/elfin-planning-cpp-mvp')
RESTORE=Path('/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_line1_diag_self_collision/20261211')


@pytest.mark.parametrize('error',[TimeoutError('CORE_DEADLINE'),RuntimeError('CORE_EXITED:2')])
def test_transport_failure_preserves_request_contacts_and_frozen_inputs(tmp_path,monkeypatch,error):
    output=tmp_path/'decision'
    matrix=read_matrix(ROOT/'docs/plans/PLANNING_CPP_JOINT_DECISION_MVP_INPUTS_20261211.json')
    receipts=[dict(query_id='failure-control',accepted=True)]
    delivered=[]
    class FailedCore:
        ready={'certification_reserve_s':1.,'response_reserve_s':.05}
        def call(self,request,*,deadline):
            # Assert the actual disk boundary before the simulated process loss.
            assert json.loads((output/'core_input.json').read_text())==request
            assert json.loads((output/'contact_quality_receipts.json').read_text())==receipts
            assert Path(request['scene_cdr_path']).read_bytes()
            delivered.append(request)
            raise error
    @contextmanager
    def native(*args,**kwargs):yield object()
    @contextmanager
    def core(*args,**kwargs):yield FailedCore()
    def box(fixture,core,*,deadline,timings):
        timings.update(proposal_count=1,evaluated_count=1)
        return dict(id=fixture['context'].domain.instance_id),receipts
    monkeypatch.setattr(decision_rehearsal,'NativeCertificateRuntime',native)
    monkeypatch.setattr(decision_rehearsal,'direct_core',core)
    monkeypatch.setattr(decision_rehearsal,'box_dto',box)
    result=decision_rehearsal.run(matrix,'inputs03_seed0',output,'unused-baseline','unused-candidate',
        replay_tools=ROOT/'scripts/production',restore_tools=RESTORE)
    assert result['verdict']=='BLOCKED' and result['reasons']==[str(error)]
    assert result['error_type']==type(error).__name__ and not result['core_response_available']
    assert result['elapsed_s']>=result['input_s']+result['core_s']
    assert result['failure_capture_s']>0 and abs(result['timing']['closure_error_s'])<1e-6
    assert json.loads((output/'result.json').read_text())==result
    manifest=json.loads((output/'failed_input/manifest.json').read_text())
    assert {'scene.cdr','prepare_request.cdr','surface.cdr','volume.states','volume.active','contact.support'}<=set(manifest['payload_inventory'])
    assert read_cdr(output/'failed_input',manifest['payload_inventory']['scene.cdr'])==Path(delivered[0]['scene_cdr_path']).read_bytes()
    assert json.loads((output/'input_timing.json').read_text())==result['input_stages']
    assert not (output/'core_result.json').exists()
