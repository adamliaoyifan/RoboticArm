"""Synthetic controls only: never consume the unfinished actual build/campaign."""
import copy
import importlib.util
import json
from pathlib import Path

import pytest

SPEC = importlib.util.spec_from_file_location('offline_audit_under_test', Path(__file__).with_name('offline_audit.py'))
audit = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(audit)


def sample_rows():
    corpus = [dict(request_id=f'request-{i}', scene_sha256=f'scene-{i}',request_sha256=f'raw-{i}') for i in range(3)]
    rows = [dict(index=i,request_id=source['request_id'],scene_sha256=source['scene_sha256'],
                 elapsed_s=2.,rss_bytes=1024,diagnostics=dict(timings_s=dict(scene_lookup=.1,scene_decode=.2,scene_build=.3),
                 scene_cache=dict(hit=bool(i),retained_scenes=1,retained_cdr_bytes=512))) for i,source in enumerate(corpus)]
    return corpus, rows


def test_healthy_benchmark_recomputes_rows_and_five_pairs():
    corpus, rows = sample_rows()
    computed = audit.benchmark_run(rows,corpus,'new',2048)
    assert computed['preparation_total_s'] == pytest.approx(1.8)
    runs = [dict(pair=pair,mode=mode,preparation_total_s=10. if mode=='old' else 7.,
                 request_p95_s=2. if mode=='old' else 1.5) for pair in range(1,6) for mode in ('old','new')]
    result = audit.benchmark_gate(runs)
    assert result['preparation_reduction_fraction'] == pytest.approx(.3)
    assert result['request_p95_ratio'] == .75


@pytest.mark.parametrize('change', ['missing_row','wrong_request','wrong_scene','rss','retained_scenes','nan'])
def test_benchmark_rows_refuse_incomplete_identity_and_resource_drift(change):
    corpus, rows = sample_rows()
    if change == 'missing_row':rows.pop()
    elif change == 'wrong_request':rows[1]['request_id']='other'
    elif change == 'wrong_scene':rows[1]['scene_sha256']='other'
    elif change == 'rss':rows[1]['rss_bytes']=2049
    elif change == 'retained_scenes':rows[1]['diagnostics']['scene_cache']['retained_scenes']=2
    else:rows[1]['elapsed_s']=float('nan')
    with pytest.raises(ValueError):audit.benchmark_run(rows,corpus,'new',2048)


@pytest.mark.parametrize('change',['missing_pair','duplicate_pair','poor_reduction','p95_regression'])
def test_benchmark_aggregate_cannot_pass_with_missing_work_or_regression(change):
    runs=[dict(pair=p,mode=m,preparation_total_s=10. if m=='old' else 7.,request_p95_s=2.)
          for p in range(1,6) for m in ('old','new')]
    if change=='missing_pair':runs.pop()
    elif change=='duplicate_pair':runs[-1]=copy.deepcopy(runs[1])
    else:
        for row in runs:
            if row['mode']=='new':row['preparation_total_s' if change=='poor_reduction' else 'request_p95_s']=9.9
    with pytest.raises(ValueError):audit.benchmark_gate(runs)


def test_exact_collection_identity_and_zero_skips():
    nodes=['src/p/test_example.py::test_one','src/p/test_example.py::TestCase::test_two[a]']
    xml=b'<testsuites><testsuite tests="2" failures="0" errors="0" skipped="0"><testcase classname="src.p.test_example" name="test_one"/><testcase classname="src.p.test_example.TestCase" name="test_two[a]"/></testsuite></testsuites>'
    assert audit.check_test_identities(nodes,xml)==2
    with pytest.raises(ValueError,match='IDENTITY'):audit.check_test_identities(nodes,xml.replace(b'test_two[a]',b'test_other'))
    with pytest.raises(ValueError):audit.check_test_identities(nodes,xml.replace(b'name="test_one"/>',b'name="test_one"><skipped/></testcase>'))
    with pytest.raises(ValueError):audit.check_test_identities(nodes+nodes,xml)


@pytest.mark.parametrize('selector,nodes', [
    ('src/p/test_example.py', ['src/p/test_example.py::test_one[a]']),
    ('src/p/test_example.py::TestCase', ['src/p/test_example.py::TestCase::test_one[a]']),
    ('src/p/test_example.py::test_one', ['src/p/test_example.py::test_one']),
    ('src/p/test_example.py::test_one', ['src/p/test_example.py::test_one[valid]',
                                      'src/p/test_example.py::test_one[refused]']),
    ('src/p/test_example.py::TestCase::test_one', ['src/p/test_example.py::TestCase::test_one[a]']),
    ('src/p/test_example.py::test_one[valid]', ['src/p/test_example.py::test_one[valid]']),
    ('src/p/test_example.py::test_one[a::b]', ['src/p/test_example.py::test_one[a::b]']),
])
def test_requested_pytest_collectors_and_parameter_cases(selector, nodes):
    assert audit.requested_test_is_collected(selector, nodes)


@pytest.mark.parametrize('selector,node', [
    ('src/p/test_example.py', 'src/p/test_example.py_extra::test_one'),
    ('src/p/test_example.py::TestCase', 'src/p/test_example.py::TestCaseExtra::test_one'),
    ('src/p/test_example.py::test_one', 'src/p/test_example.py::test_one_extra[valid]'),
    ('src/p/test_example.py::test_one', 'src/p/test_other.py::test_one[valid]'),
    ('src/p/test_example.py::test_one', 'src/p/test_example.py::test_one[valid'),
    ('src/p/test_example.py::test_one[valid]', 'src/p/test_example.py::test_one[valid-extra]'),
    ('src/p/test_example.py::test_one[valid]', 'src/p/test_example.py::test_one[valid][extra]'),
    ('src/p/test_example.py::test_one[valid]', 'src/p/test_example.py::test_one[valid]::extra'),
    ('src/p/test_example.py::test_one[a::b]', 'src/p/test_example.py::test_one[a::b]::extra]'),
])
def test_requested_pytest_selector_refuses_similar_prefixes(selector, node):
    assert not audit.requested_test_is_collected(selector, [node])


def test_parameter_selection_does_not_weaken_exact_executed_identity():
    selector='src/p/test_example.py::test_one'
    nodes=[selector+'[valid]', selector+'[refused]']
    xml=b'<testsuites><testsuite tests="2"><testcase classname="src.p.test_example" name="test_one[valid]"/><testcase classname="src.p.test_example" name="test_one[refused]"/></testsuite></testsuites>'
    assert audit.requested_test_is_collected(selector, nodes)
    assert audit.check_test_identities(nodes, xml)==2
    with pytest.raises(ValueError,match='COLLECTED_EXECUTED_IDENTITY_MISMATCH'):
        audit.check_test_identities(nodes, xml.replace(b'test_one[refused]', b'test_one[other]'))


def prefilter_fixture():
    rows=[dict(case='seed0' if i<107 else 'seed1',request=f'file-{i}',response=f'response-{i}',
               request_sha256=f'request-sha-{i}',response_sha256=f'response-sha-{i}',request_id=f'request-{i}',
               expected_terminal_negative=i<107,native_positive=107<=i<126,
               native_reason='LOCAL_PATHS_VALID' if 107<=i<126 else 'NO_PLACE_LOCAL_BRANCH',
               rejected=i<107,release_overlap=i<107) for i in range(128)]
    rows[125]=copy.deepcopy(rows[107])
    indexed=[dict(**{key:row[key] for key in ('case','request','response','request_sha256','response_sha256','request_id')},
                  kind='local',control=i==125,complete=row['native_positive'],reason=row['native_reason'],
                  pick_branches=2 if row['native_positive'] else 0,place_branches=2 if row['native_positive'] else 0)
             for i,row in enumerate(rows)]
    record=dict(rows=rows,workload_count=128,archived_release_negatives=107,rejected_release_negatives=107,
                native_legal_controls=19,legal_control_false_rejections=0,new_native_rpcs=0,gazebo_starts=0,passed=True)
    return record,dict(cases=indexed)


def test_prefilter_full_indexed_memberships_and_unique_positive_witnesses():
    record,index=prefilter_fixture()
    result=audit.prefilter_numbers(record,index)
    assert result['native_legal_controls']==19
    assert result['unique_native_legal_controls']==18
    assert result['unique_native_requests']==127
    assert result['duplicate_workload_memberships']==1
    record['rows'].reverse()
    assert audit.prefilter_numbers(record,index)==result


@pytest.mark.parametrize('change',['missed_negative','false_rejection','missing_positive','duplicate_request','lying_summary'])
def test_prefilter_recomputes_rows_despite_passed_true(change):
    record,index=prefilter_fixture()
    if change=='missed_negative':record['rows'][0]['rejected']=False
    elif change=='false_rejection':record['rows'][107]['rejected']=True
    elif change=='missing_positive':record['rows'][107]['native_positive']=False
    elif change=='duplicate_request':record['rows'][0]['request']=record['rows'][1]['request']
    else:record['rejected_release_negatives']=106
    with pytest.raises(ValueError):audit.prefilter_numbers(record,index)


@pytest.mark.parametrize('change',['unindexed_duplicate','missing_membership','wrong_hash','wrong_role',
                                   'duplicate_index_role','unqualified_positive','duplicate_result_drift'])
def test_prefilter_refuses_membership_and_qualification_drift(change):
    record,index=prefilter_fixture()
    if change=='unindexed_duplicate':record['rows'][108]=copy.deepcopy(record['rows'][107])
    elif change=='missing_membership':record['rows'].pop(125)
    elif change=='wrong_hash':record['rows'][0]['response_sha256']='other-response'
    elif change=='wrong_role':record['rows'][107]['expected_terminal_negative']=True
    elif change=='duplicate_index_role':index['cases'][125]['control']=False
    elif change=='unqualified_positive':index['cases'][107]['pick_branches']=0
    else:record['rows'][125]['checked_boxes']=999
    with pytest.raises(ValueError):audit.prefilter_numbers(record,index)


def layout_fixture():
    result=dict(status='pass',missing_inputs=[],score_fields=list(audit.SCORE_FIELDS),decisions=[],certified_scores=84,archived_incumbents=18)
    for case,counts,events in (('original3',(14,6,12),(1,2,4)),('seed0',(17,10,7),(1,4,2)),('seed2',(12,4,2),(1,1,2))):
        for box,(count,event_count) in enumerate(zip(counts,events),1):
            scores=[]
            for index in range(count):
                cid=f'{case}:{box}:{index}'
                score=[False,0.,0,0,-10,-10,1,.1,-.1,.1,.1,100,cid]
                scores.append(dict(certificate_index=index,candidate_id=cid,score=score,timing_binding=dict(
                    candidate_id=cid,duration_ns=100,parameterization_trace_index=0,timed_legs_trace_index=1,
                    plan_ready_trace_index=3,branch_id=cid+':pick:branch')))
            parity=[dict(certificate_index=index,fields={key:dict(recomputed=value,archived=value)
                    for key,value in zip(audit.SCORE_FIELDS,scores[index]['score'])}) for index in range(event_count)]
            result['decisions'].append(dict(case=case,box_index=box,certified_scores=scores,old_incumbent_parity=parity,
                arrival_order_checks=16,old_winner=scores[event_count-1],new_winner=scores[0],
                new_decision=dict(winner_certificate_index=0,winner=scores[0]['candidate_id'])))
    return result


def test_layout_healthy_full_counts_and_all_fields():
    assert audit.layout_numbers(layout_fixture())['archived_incumbents']==18


@pytest.mark.parametrize('change',['missing_decision','missing_score','wrong_timing_cid','wrong_field','wrong_incumbent','field_schema'])
def test_layout_refuses_incomplete_or_nonidentical_replay(change):
    record=layout_fixture();decision=record['decisions'][0]
    if change=='missing_decision':record['decisions'].pop()
    elif change=='missing_score':decision['certified_scores'].pop()
    elif change=='wrong_timing_cid':decision['certified_scores'][0]['timing_binding']['candidate_id']='other'
    elif change=='wrong_field':decision['old_incumbent_parity'][0]['fields']['neighbor_gap_m']['archived']=.2
    elif change=='wrong_incumbent':decision['old_winner']=decision['certified_scores'][1]
    else:record['score_fields'][0]='different'
    with pytest.raises(ValueError):audit.layout_numbers(record)


def test_collision_parity_healthy_and_counterexample():
    corpus,_=sample_rows()
    rows=[dict(index=i,**source,cache_hit=bool(i),fresh_collision=bool(i),cached_collision=bool(i)) for i,source in enumerate(corpus)]
    assert audit.collision_rows(rows,corpus)['mismatches']==0
    rows[1]['cached_collision']=False
    with pytest.raises(ValueError,match='PARITY'):audit.collision_rows(rows,corpus)
    rows[1]['cached_collision']=True;rows[1]['request_sha256']='drift'
    with pytest.raises(ValueError,match='IDENTITY'):audit.collision_rows(rows,corpus)


def controls_fixture():
    positives=('positive-cold','positive-warm','different-seed-target-same-scene','evicted-scene-positive')
    negatives=('warm-limits-negative','warm-model-negative','warm-scene-sha-negative','collision-negative-cold','collision-negative-warm')
    rows=[dict(control=name,success=name in positives,complete=True,checked_states=2,
               diagnostics=dict(scene_cache=dict(hit='warm' in name))) for name in (*positives,*negatives)]
    rows.append(dict(control='eight-concurrent-independent-queries',success=True))
    return rows


def test_functional_controls_require_positives_negatives_warm_checks_and_concurrency():
    rows=controls_fixture()
    assert audit.functional_rows(rows,'fixed-state parity 530/530')['service_controls']==10
    for name,key,value in (('positive-cold','success',False),('warm-model-negative','success',True),
                           ('collision-negative-warm','checked_states',0),('eight-concurrent-independent-queries','success',False)):
        broken=copy.deepcopy(rows);next(row for row in broken if row['control']==name)[key]=value
        with pytest.raises(ValueError):audit.functional_rows(broken,'fixed-state parity 530/530')
    with pytest.raises(ValueError):audit.functional_rows(rows,'fixed-state parity 529/530')


def test_product_identity_uses_bytes_instead_of_head_revision(tmp_path):
    directory=tmp_path/'evidence';directory.mkdir();work=tmp_path/'work';work.mkdir()
    files={}
    for index in range(4):
        path=work/f'runtime{index}.hpp';path.write_text(f'file{index}')
        files[path.name]=audit.file_sha(path)
    cmake=work/'src/luggage_planning/CMakeLists.txt';cmake.parent.mkdir(parents=True)
    cmake.write_bytes(b'production\nif(BUILD_TESTING)\nchanged test registration\n')
    identity=dict(schema='snapshot-ik-product-source-v1',implementation_revision='historical_4dc7b231',files=files,
                  cmake_product_prefix_sha256=audit.digest(b'production\n'))
    (directory/'product_source_identity.json').write_text(json.dumps(identity))
    assert audit.product_identity(audit.Inputs(),directory,work)['implementation_revision']=='historical_4dc7b231'
    (work/'runtime0.hpp').write_text('drift')
    with pytest.raises(ValueError,match='SHA'):audit.product_identity(audit.Inputs(),directory,work)


@pytest.fixture
def dispatch_fixture(tmp_path,monkeypatch):
    workspace=tmp_path/'isolated';workspace.mkdir()
    source=workspace/'source.py';source.write_text('stable source')
    revision='a'*40
    monkeypatch.setattr(audit,'workspace_identity',lambda path:revision)
    gate=dict(schema='capacity-geometry-engineering-gate-v1',passed=True,workspace=str(workspace),product_revision=revision,
              checks={name:dict(passed=True,scope='synthetic fixture') for name in audit.REQUIRED_CHECKS},
              inputs={str(source):audit.file_sha(source)},scope=copy.deepcopy(audit.SCOPE))
    gate_path=tmp_path/'gate.json';gate_path.write_text(json.dumps(gate))
    bundle=dict(schema='current-policy-capacity-dispatch-v1',workspace=str(workspace),product_revision=revision,
                engineering_gate=str(gate_path),protected_files={**gate['inputs'],str(gate_path):audit.file_sha(gate_path)},spatial_geometry_update='not_evaluated; temporal only')
    bundle_path=tmp_path/'bundle.json';bundle_path.write_text(json.dumps(bundle))
    return gate_path,bundle_path,source


def test_dispatch_healthy_binds_immutable_gate(dispatch_fixture):
    gate,bundle,_=dispatch_fixture
    before=gate.read_bytes()
    result=audit.bind_dispatch(bundle,gate)
    assert result['passed'] is True and result['gate_sha256']==audit.digest(before)
    assert gate.read_bytes()==before


@pytest.mark.parametrize('change',['input_drift','missing_required','missing_protection','wrong_revision','overclaimed_scope','passed_false','wrong_gate_path'])
def test_dispatch_negative_controls(dispatch_fixture,change):
    gate_path,bundle_path,source=dispatch_fixture
    gate=json.loads(gate_path.read_text());bundle=json.loads(bundle_path.read_text())
    if change=='input_drift':source.write_text('changed')
    elif change=='missing_required':gate['checks'].pop('scene_cache_performance')
    elif change=='missing_protection':bundle['protected_files'].pop(str(source))
    elif change=='wrong_revision':bundle['product_revision']='b'*40
    elif change=='overclaimed_scope':gate['scope']['spatial_geometry_update']='passed'
    elif change=='wrong_gate_path':bundle['engineering_gate']=str(gate_path.with_name('other_gate.json'))
    else:gate['passed']=False
    gate_path.write_text(json.dumps(gate));bundle['protected_files'][str(gate_path)]=audit.file_sha(gate_path)
    bundle_path.write_text(json.dumps(bundle))
    assert audit.bind_dispatch(bundle_path,gate_path)['passed'] is False


def test_historical_first_validation_is_mandatory_but_not_live_protection(tmp_path):
    import gzip
    path=tmp_path/'old.cdr.gz';raw=b'original archived request'
    path.write_bytes(gzip.compress(raw))
    inputs=audit.Inputs()
    inputs.historical(path,stored_sha=audit.file_sha(path),raw_sha=audit.digest(raw))
    assert str(path) in inputs.historical_hashes and str(path) not in inputs.hashes
    assert inputs.historical_sizes[str(path)]==path.stat().st_size
    with pytest.raises(ValueError,match='HISTORICAL_RAW_SHA'):
        audit.Inputs().historical(path,raw_sha=audit.digest(b'changed'))
    with pytest.raises(ValueError,match='HISTORICAL_STORED_SHA'):
        audit.Inputs().historical(path,stored_sha='0'*64,raw_sha=audit.digest(raw))


def test_cli_binding_is_exclusive_and_never_rewrites_gate(dispatch_fixture,tmp_path):
    import os
    import subprocess
    import sys
    gate_path,bundle_path,_=dispatch_fixture
    gate=json.loads(gate_path.read_text());bundle=json.loads(bundle_path.read_text())
    work=Path(gate['workspace'])
    for command in (['git','init','-q',str(work)],['git','-C',str(work),'add','source.py'],
                    ['git','-C',str(work),'-c','user.name=Synthetic Audit','-c','user.email=audit@example.invalid',
                     'commit','-qm','synthetic isolated product']):
        subprocess.run(command,check=True,capture_output=True)
    revision=subprocess.check_output(['git','-C',str(work),'rev-parse','HEAD'],text=True).strip()
    gate['product_revision']=bundle['product_revision']=revision
    gate_path.write_text(json.dumps(gate));bundle['protected_files'][str(gate_path)]=audit.file_sha(gate_path)
    bundle_path.write_text(json.dumps(bundle));before=gate_path.read_bytes()
    output=tmp_path/'offline.json'
    command=[sys.executable,str(Path(audit.__file__)),'--bundle',str(bundle_path),'--gate',str(gate_path),'--output',str(output)]
    result=subprocess.run(command,capture_output=True,text=True,env=dict(os.environ,PYTHONDONTWRITEBYTECODE='1'))
    assert result.returncode==0,result.stderr
    assert json.loads(output.read_text())['passed'] is True and gate_path.read_bytes()==before
    original=output.read_bytes()
    again=subprocess.run(command,capture_output=True,text=True)
    assert again.returncode!=0 and output.read_bytes()==original and gate_path.read_bytes()==before


def test_missing_engineering_prerequisites_report_all_required_scopes(tmp_path):
    result=audit.engineering_gate(tmp_path,tmp_path/'no_isolated_workspace')
    assert result['passed'] is False and set(result['checks'])==set(audit.REQUIRED_CHECKS)
    assert all(row['passed'] is False and row['scope'] for row in result['checks'].values())
