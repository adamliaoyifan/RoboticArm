"""Independent receipt joins, raw integrity and pre-pick applicability controls."""
from dataclasses import asdict
import gzip
import hashlib
import json
import pytest
from luggage_planning.joint_operation.box_ledger import BoxLedger,BoxReceipt
from skip_capture_audit import audit_skips
from reference_capture_audit import stopped_before_execution


def fixture(run):
    model='pickup_box_1';arrival='arrival1'
    physical=run/'runtime/physical_attachment/pickup_removal/removal1'
    physical.mkdir(parents=True)
    binding=dict(arrival_id=arrival,request_id='remove1',owner_token='owner1',expected_box_id=model)
    (physical/'request.json').write_text(json.dumps(binding))
    def poses(names):
        return 'header {\n stamp { sec: 100 }\n}\n'+''.join(
            'pose {\n name: "'+name+'"\n position { z: 1 }\n orientation { w: 1 }\n}\n'
            for name in names)
    (physical/'before.txt').write_text(poses([model,'robot']))
    (physical/'after.txt').write_text(poses(['robot']))
    digest=hashlib.sha256((physical/'request.json').read_bytes()+(physical/'after.txt').read_bytes()).hexdigest()
    (physical/'result.json').write_text(json.dumps(dict(receipt_id=digest,success=True,
        pickup_clear_confirmed=True,arrival_id=arrival,removed_box_id=model)))
    ledger=BoxLedger();ledger.present(arrival,1)
    ledger.record(BoxReceipt(arrival,1,'SKIPPED','terminal1','safe skip',motion_terminal=True,
        empty_confirmed=True,pickup_clear_confirmed=True,removal_receipt=digest))
    folder=run/'runtime/execution/100_skip_abcdef';folder.mkdir(parents=True)
    value=dict(request=dict(arrival_id=arrival,may_have_payload=False,physical_placed=False,failed_plan_digest=''),
        outcome=dict(disposition='SKIPPED',recovery=None,
            safety=dict(motion_terminal=True,empty_confirmed=True,attachment_certain=True,owner_token='owner1'),
            removal=dict(receipt_id=digest,arrival_id=arrival,success=True,pickup_clear_confirmed=True)))
    def write_boundary():
        raw=json.dumps(value).encode();packed=gzip.compress(raw)
        name='00001_skip_outcome.json.gz';(folder/name).write_bytes(packed)
        (folder/'manifest.json').write_text(json.dumps(dict(records=[dict(file=name,bytes=len(raw),
            sha256=hashlib.sha256(raw).hexdigest(),stored_bytes=len(packed),
            stored_sha256=hashlib.sha256(packed).hexdigest())])))
    write_boundary()
    driver=dict(capture_complete=True,outcome='BOX_SEQUENCE_PROCESSED_WITH_SKIPS',completed_boxes=[],
        stages=[dict(stage='box1_prepare',outcome='refused'),dict(stage='box1_safe_skip',outcome='pass')],
        records=[],arrival_ledger=json.loads(json.dumps(ledger.report())))
    return driver,physical,folder,value,write_boundary


@pytest.mark.parametrize('damage',['healthy','held','extra_execution','boundary','physical_bytes','model_present',
    'ledger','missing_removal','wrong_arrival','runtime_removal','placed'])
def test_skip_evidence_cannot_be_replaced_by_success_flags(tmp_path,damage):
    driver,physical,folder,value,write=fixture(tmp_path)
    if damage=='held':
        value['request'].update(may_have_payload=True,failed_plan_digest='held-plan');write()
        driver['stages'].insert(1,dict(stage='box1_execute',outcome='refused'))
    elif damage=='extra_execution':(tmp_path/'runtime/execution/old_execute').mkdir()
    elif damage=='boundary':(folder/'00001_skip_outcome.json.gz').write_bytes(gzip.compress(b'{}'))
    elif damage=='physical_bytes':(physical/'after.txt').write_text('changed')
    elif damage=='model_present':
        (physical/'after.txt').write_bytes((physical/'before.txt').read_bytes())
    elif damage=='ledger':driver['arrival_ledger']['loaded']=1
    elif damage=='missing_removal':(physical/'result.json').unlink()
    elif damage=='wrong_arrival':value['request']['arrival_id']='other';write()
    elif damage=='placed':value['request']['physical_placed']=True;write()
    elif damage=='runtime_removal':value['outcome']['removal']['receipt_id']='other';write()
    report=audit_skips(tmp_path,driver)
    assert report['verdict']==('PASS' if damage in ('healthy','extra_execution') else 'INCOMPLETE')
    assert report['prepick_only'] is (damage=='healthy')
    assert stopped_before_execution(tmp_path,driver,report) is (damage=='healthy')


@pytest.mark.parametrize('damage',['healthy','missing_leg','nonterminal','binding','owner'])
def test_held_skip_requires_all_three_actual_dispatch_and_terminal_receipts(tmp_path,damage):
    driver,physical,folder,value,write=fixture(tmp_path)
    value['request'].update(may_have_payload=True,failed_plan_digest='original')
    value['outcome']['recovery']=dict(success=True,receipt_id='return-route',failed_plan_digest='original',
        motion_terminal=True,empty_confirmed=True,release_confirmed=True,owner_token='other' if damage=='owner' else 'owner1')
    driver['arrival_ledger']['receipts'][0]['recovery_receipt']='return-route'
    driver['stages'].insert(1,dict(stage='box1_execute',outcome='refused'))
    write()
    manifest=json.loads((folder/'manifest.json').read_text())
    def append(name,value):
        raw=json.dumps(value).encode();packed=gzip.compress(raw)
        name=str(len(manifest['records']))+'_'+name+'.json.gz';(folder/name).write_bytes(packed)
        manifest['records'].append(dict(file=name,bytes=len(raw),sha256=hashlib.sha256(raw).hexdigest(),
            stored_bytes=len(packed),stored_sha256=hashlib.sha256(packed).hexdigest()))
    append('held_return_plan',dict(route_digest='return-route',failed_plan_digest='original',certificate_ids=['cert0','cert1','cert2']))
    for index in range(3):
        if damage=='missing_leg' and index==2:continue
        append('held_return_motion',dict(index=index,success=True,terminal=damage!='nonterminal',submitted=True,
                                        controller_status=4,moveit_error_code=1))
        append('recovery_motion_admission',dict(index=index,route_digest='wrong' if damage=='binding' else 'return-route',
            failed_plan_digest='original',native_validation_id='native-cert-'+str(index)))
    (folder/'manifest.json').write_text(json.dumps(manifest))
    result=audit_skips(tmp_path,driver)
    assert result['verdict']==('PASS' if damage=='healthy' else 'INCOMPLETE')
    assert not result['prepick_only']
    if damage=='healthy':assert len(result['skipped'][0]['recovery']['controller_legs'])==3
