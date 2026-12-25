"""Scoring-side volume, sparse loading and the exact dual-metric gate."""
from dataclasses import asdict
import importlib.util
from pathlib import Path

import pytest
from luggage_planning.joint_operation.box_ledger import BoxLedger,BoxReceipt

spec=importlib.util.spec_from_file_location('joint_capacity_report',Path(__file__).with_name('joint_capacity_report.py'))
report=importlib.util.module_from_spec(spec);spec.loader.exec_module(report)


def fixture(loaded,processed=30):
    ids=['inch'+str(i) for i in (20,22,24,26,28,30)]
    workload=dict(seed=0,boxes=[dict(index=i+1,catalog_id=ids[i//5],nominal_dimensions_wdh=[.2,.3,.4]) for i in range(30)])
    ledger=BoxLedger()
    for index in range(1,processed+1):
        arrival='arrival-'+str(index);ledger.present(arrival,index)
        receipt=(BoxReceipt(arrival,index,'LOADED',arrival,'complete',True,True,True,True,True,
                    measured_dimensions=(.21,.3,.4)) if index in loaded else
                 BoxReceipt(arrival,index,'SKIPPED',arrival,'removed',motion_terminal=True,
                    empty_confirmed=True,pickup_clear_confirmed=True,removal_receipt='removed-'+str(index)))
        ledger.record(receipt)
    return workload,dict(arrival_ledger=ledger.report(),completed_boxes=[dict(index=i) for i in sorted(loaded)])


def test_sparse_loaded_volume_uses_scoring_artifact_and_true_chamfer_hull():
    workload,driver=fixture({1,3})
    hull=dict(schema_version=2,frame_id='container_link',length=2.,width=2.,floor_z=.53,ceiling_z=2.53,
              chamfer=dict(side='positive_y',floor_y=0.,wall_y=1.,wall_z=1.53))
    row=report.score_sequence(workload,driver,hull,evidence_complete=True)
    assert row['N_loaded']==2 and row['skipped']==28 and row['loaded_indices']==[1,3]
    assert row['hull_volume_m3']==pytest.approx(7.) and row['eta']==pytest.approx(2*.2*.3*.4/7.)
    assert row['online_measured_loaded_volume_m3']>row['artifact_loaded_volume_m3']
    assert row['full_sequence_complete']


def rows():
    return [dict(seed=seed,mode=mode,N_loaded=3,eta=.1,full_sequence_complete=True)
            for seed in (0,1,2) for mode in ('legacy','joint')]


def test_aggregate_gain_keeps_individual_regression_visible():
    values=rows()
    values[1].update(N_loaded=2,eta=.09);values[3].update(N_loaded=5,eta=.13)
    result=report.compare(values,mandatory_gates={'safety':True})
    assert result['capacity']=='improved'
    assert result['sequences'][0]['count_delta']==-1 and result['sequences'][0]['eta_delta']<0


@pytest.mark.parametrize('damage',['count','eta','equal','incomplete','safety','missing'])
def test_gain_requires_both_metrics_and_all_fixed_sequences_and_gates(damage):
    values=rows();values[1].update(N_loaded=4,eta=.12);gates={'safety':True}
    if damage=='count':values[1]['N_loaded']=2
    if damage=='eta':values[1]['eta']=.09
    if damage=='equal':values=rows()
    if damage=='incomplete':values[0]['full_sequence_complete']=False
    if damage=='safety':gates['safety']=False
    if damage=='missing':values.pop()
    result=report.compare(values,mandatory_gates=gates)
    assert result['capacity']==('not_evaluated' if damage in ('incomplete','safety','missing') else 'not_demonstrated')


def test_runner_and_campaign_preserve_skip_outcome_without_claiming_full_loading(tmp_path):
    from luggage_sim_runtime.supervision import driver_facts
    from qualification_campaign import classify_case,CampaignError
    import json
    _,driver=fixture({1,3})
    driver.update(outcome='BOX_SEQUENCE_PROCESSED_WITH_SKIPS',capture_complete=True,stop_classification='experiment_limit')
    run=dict(capture_complete=True,residuals_after=[],missing=[],box_count=30)
    result = driver_facts(driver, 0, start=True)
    assert result['outcome'] == 'BOX_SEQUENCE_PROCESSED_WITH_SKIPS'
    assert result['status'] == 'INCOMPLETE'
    run['outcome'] = result['outcome']
    (tmp_path/'driver').mkdir()
    (tmp_path/'manifest.json').write_text(json.dumps(run))
    (tmp_path/'driver/manifest.json').write_text(json.dumps(driver))
    replay = classify_case(tmp_path, 0)
    assert replay['classification'] == 'sequence_processed_with_skips'
    assert replay['completed_boxes'] == 2
    driver['arrival_ledger']['receipts'][1]['pickup_clear_confirmed']=False
    assert driver_facts(driver, 0, start=True)['status'] == 'INCOMPLETE'
    (tmp_path/'driver/manifest.json').write_text(json.dumps(driver))
    with pytest.raises(CampaignError,match='CASE_SKIP_RECEIPTS_INCOMPLETE'):classify_case(tmp_path,0)


def test_incomplete_capture_preserves_per_sequence_loaded_receipts(tmp_path,monkeypatch):
    import hashlib,json,sys
    workload,driver=fixture({1,3},processed=3)
    driver.update(reason='CASE_WALL_BUDGET',stop_classification='time_limit',capture_complete=False)
    run=tmp_path/'run';(run/'driver').mkdir(parents=True)
    (run/'driver/manifest.json').write_text(json.dumps(driver))
    (run/'manifest.json').write_text(json.dumps(dict(capture_complete=False,missing=['window'],residuals_after=[])))
    source=tmp_path/'workload.json';source.write_text(json.dumps(workload))
    contract=tmp_path/'contract.json'
    contract.write_text(json.dumps(dict(cases=[dict(seed=0,mode='legacy',evidence=str(run),workload=str(source),exit_code=1)],
        hull=dict(schema_version=2,frame_id='container_link',length=2.,width=2.,floor_z=.53,ceiling_z=2.53),
        mandatory_gates={'safety':False},frozen_files={str(source):hashlib.sha256(source.read_bytes()).hexdigest()})))
    output=tmp_path/'report'
    monkeypatch.setattr(sys,'argv',['joint_capacity_report','--contract',str(contract),'--output',str(output)])
    report.main()
    result=__import__('json').loads((output/'summary.json').read_text())
    row=result['sequences'][0]['A']
    assert row['N_loaded']==2 and row['processed']==3 and row['loaded_indices']==[1,3]
    assert row['stop_reason']=='CASE_WALL_BUDGET' and not row['evidence_complete']
    assert row['evidence_reasons'] and result['capacity']=='not_evaluated'


def test_identical_exact_utilization_cannot_pass_from_float_roundoff():
    values=rows()
    for row in values:row['eta_fraction']=[1,10]
    values[1]['eta']=.10000000000000002
    result=report.compare(values,mandatory_gates={'safety':True})
    assert result['capacity']=='not_demonstrated'
    assert result['sequences'][0]['eta_delta']==0.
    assert result['mean_eta_fraction']=={'legacy':[1,10],'joint':[1,10]}
