"""Diagnostic failures do not alter scheduling or authorize a plan."""
import json
from pathlib import Path
import pytest
from luggage_planning.joint_operation.collection_diagnostics import CollectionDiagnostics
from test_position_batches import batch_bundle
from test_joint_search import run,displaced


def test_bounded_writer_records_loss_and_rejects_nan(tmp_path):
    sink=CollectionDiagnostics('r',root=tmp_path,limit=600)
    sink.emit('first',value=1)
    sink.emit('oversize',value='x'*1000)
    sink.close()
    health=json.loads((sink.folder/'health.json').read_text())
    assert health['events']==1 and not health['complete'] and health['error']=='T1_BYTE_LIMIT'
    assert health['bytes']==(sink.folder/'events.jsonl').stat().st_size
    bad=CollectionDiagnostics('bad',root=tmp_path)
    bad.emit('invalid',value=float('nan'));bad.close()
    assert not json.loads((bad.folder/'health.json').read_text())['complete']


@pytest.mark.parametrize('mode',['success','deferred','cancelled','write_failure'])
def test_instrumented_dispatch_and_result_match_control(tmp_path,monkeypatch,mode):
    frozen=batch_bundle()[:2]
    def perform(root):
        if root is None:monkeypatch.delenv('ELFIN_PLACEMENT_COLLECTION',raising=False)
        else:monkeypatch.setenv('ELFIN_PLACEMENT_COLLECTION',str(root))
        values=batch_bundle();values=(*frozen,*values[2:])
        context,candidate,clock,phases,connections,certificate,planner=values
        planner.placement_policy='priority';second=displaced(candidate,context.snapshot)
        fired=[False];cancel=[False]
        if mode=='deferred':
            def after(phase,kwargs):
                if not fired[0]:clock.now+=19.;fired[0]=True
            phases.after=after
        if mode=='cancelled':
            original=certificate.certify
            def certify(*args,**kwargs):
                value=original(*args,**kwargs);cancel[0]=True;return value
            certificate.certify=certify
        result=run(values,(candidate,second),cancelled=lambda:cancel[0],
            solution_score=lambda c:(0 if c.candidate_id==candidate.candidate_id else 1,))
        def calls(rows):
            return [(*row[:-1],{k:v for k,v in row[-1].items() if not callable(v)}) for row in rows]
        return result,calls(phases.calls),calls(connections.calls)
    before=perform(None)
    root=tmp_path/'capture'
    if mode=='write_failure':root.write_text('cannot make a directory')
    after=perform(root)
    assert before[0].status==after[0].status
    assert before[0].plan==after[0].plan
    assert before[1:]==after[1:]
    if mode!='write_failure':
        health=json.loads(next(root.glob('*/health.json')).read_text())
        assert health['complete']
        rows=[json.loads(l) for l in next(root.glob('*/events.jsonl')).read_text().splitlines()]
        assert [r['event_seq'] for r in rows]==list(range(1,len(rows)+1))
        dispatch={r['work_id'] for r in rows if r['event_type']=='work_dispatch'}
        finish={r['work_id'] for r in rows if r['event_type']=='work_finish'}
        assert dispatch==finish
        assert rows[-1]['event_type']=='search_exit'
