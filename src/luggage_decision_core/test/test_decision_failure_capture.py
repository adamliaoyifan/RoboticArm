"""A missing core reply must leave the complete replay input durable."""
from contextlib import contextmanager
import json
from pathlib import Path
import pytest
from luggage_decision_tools import decision_rehearsal
from luggage_decision_tools.evidence import read_cdr
from luggage_decision_tools.inputs import read_matrix

ROOT = Path(__file__).resolve().parents[3]
RESTORE=Path('/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_line1_diag_self_collision/20261211')


def run_failure(tmp_path,monkeypatch,reply):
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
            if isinstance(reply,BaseException):raise reply
            return reply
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
    assert result['verdict']=='BLOCKED'
    assert result['elapsed_s']>=result['input_s']+result['core_s']
    assert result['failure_capture_s']>0 and abs(result['timing']['closure_error_s'])<1e-6
    assert json.loads((output/'result.json').read_text())==result
    manifest=json.loads((output/'failed_input/manifest.json').read_text())
    assert {'scene.cdr','prepare_request.cdr','surface.cdr','volume.states','volume.active','contact.support'}<=set(manifest['payload_inventory'])
    assert read_cdr(output/'failed_input',manifest['payload_inventory']['scene.cdr'])==Path(delivered[0]['scene_cdr_path']).read_bytes()
    assert json.loads((output/'input_timing.json').read_text())==result['input_stages']
    return output,result


@pytest.mark.parametrize('error',[TimeoutError('CORE_DEADLINE'),RuntimeError('CORE_EXITED:2')])
def test_transport_failure_preserves_request_contacts_and_frozen_inputs(tmp_path,monkeypatch,error):
    output,result=run_failure(tmp_path,monkeypatch,error)
    assert result['reasons']==[str(error)]
    assert result['error_type']==type(error).__name__ and not result['core_response_available']
    assert not (output/'core_result.json').exists()


@pytest.mark.parametrize('complete,certificate',[
    (False,None),(False,'missing'),(True,None),(True,'missing'),
    (True,{'accepted':1}),(True,True),
])
def test_absent_or_nonboolean_certificate_preserves_failed_input(tmp_path,monkeypatch,complete,certificate):
    reply=dict(complete=complete,reason='CONTROL_NO_CERTIFIED_ROUTE')
    if certificate!='missing':reply['certificate']=certificate
    output,result=run_failure(tmp_path,monkeypatch,reply)
    assert result['reasons']==['CONTROL_NO_CERTIFIED_ROUTE'] and result['core_response_available']
    assert result['status']=='NO_CERTIFIED_PLAN_WITHIN_DEADLINE'
    assert json.loads((output/'core_result.json').read_text())==reply
    assert not (output/'box01').exists()
