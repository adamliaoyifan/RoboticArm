from types import SimpleNamespace as NS
import hashlib
import json
from pathlib import Path
import subprocess
import sys

import pytest

from native_timing import NativeTimingLedger


def row(name, stamp):
    return dict(file=name, monotonic_ns=stamp)


def test_reused_id_with_different_scene_does_not_erase_missing_call():
    ledger=NativeTimingLedger()
    ledger.request('atlas_ik',row('old',1),NS(request_id='repeat',scene_sha256='a'))
    ledger.request('atlas_ik',row('new',2),NS(request_id='repeat',scene_sha256='b'))
    ledger.response('atlas_ik',row('response',3),NS(request_id='repeat',scene_sha256='b'))
    events,missing=ledger.finish()
    assert events[0]['request']=='new' and events[0]['response']=='response'
    assert events[1]['request']=='old' and events[1]['outcome']=='not_evaluated'
    assert missing==['native response and caller terminal missing: old']


def test_ambiguous_historical_response_is_not_arbitrarily_paired():
    ledger=NativeTimingLedger();message=NS(request_id='repeat',scene_sha256='a')
    ledger.request('atlas_ik',row('one',1),message)
    ledger.request('atlas_ik',row('two',2),message)
    ledger.response('atlas_ik',row('response',3),message)
    events,missing=ledger.finish()
    assert len(events)==2 and all(e['response'] is None for e in events)
    assert len(missing)==3 and 'ambiguous' in missing[0]


def test_caller_deadline_has_duration_but_does_not_invent_native_completion():
    ledger=NativeTimingLedger()
    ledger.request('atlas_ik',row('request',1),NS(request_id='unique'))
    ledger.terminal('atlas_ik',row('terminal',4),dict(request_id='unique',
        start_monotonic_ns=2,end_monotonic_ns=4,response_received=False,reason='CANCELLED_OR_DEADLINE'))
    events,missing=ledger.finish()
    assert missing==[] and events[0]['caller_host_s']==2e-9
    assert events[0]['native_completion']=='not_evaluated'
    assert 'elapsed_s' not in events[0] and events[0]['response'] is None


@pytest.mark.parametrize('kind',['atlas_ik','certification'])
@pytest.mark.parametrize('variant',['response','caller_deadline','ambiguous'])
def test_official_timing_cli_native_boundaries(tmp_path,variant,kind):
    from rclpy.serialization import serialize_message
    from luggage_msgs.srv import RefineSnapshotToolTargetV2, ValidateRouteV2
    Service = RefineSnapshotToolTargetV2 if kind == 'atlas_ik' else ValidateRouteV2
    run=tmp_path/'run';folder=run/'runtime/prepare';folder.mkdir(parents=True)
    (run/'manifest.json').write_text(json.dumps(dict(outcome='INCOMPLETE',stages=[],
        started_monotonic_ns=0,finished_monotonic_ns=10_000_000_000)))
    journal=[]
    def record(boundary,message):
        raw=message if isinstance(message,bytes) else serialize_message(message)
        name=str(len(journal))+'.cdr';(folder/name).write_bytes(raw)
        journal.append(dict(boundary=boundary,file=name,bytes=len(raw),
            sha256=hashlib.sha256(raw).hexdigest(),monotonic_ns=len(journal)*1_000_000_000))
    request=Service.Request(request_id='call')
    if kind=='atlas_ik': request.scene_sha256='scene'
    else: request.scene_digest='scene'; request.route_digest='route'
    record(kind+'_request',request)
    if variant=='ambiguous':record(kind+'_request',request)
    if variant!='caller_deadline':
        response=Service.Response(request_id='call')
        if kind=='atlas_ik':
            response.scene_sha256='scene'; response.complete=True
            response.success=False; response.reason='NO_VALID_IK'
        else:
            response.scene_digest='scene'; response.route_digest='route'
            response.result=0; response.all_valid=True
        record(kind+'_response',response)
    if variant!='ambiguous':
        record(kind+'_terminal',json.dumps(dict(request_id='call',start_monotonic_ns=0,
            end_monotonic_ns=2_000_000_000,response_received=variant=='response',
            reason='NO_VALID_IK' if variant=='response' else 'CANCELLED_OR_DEADLINE')).encode())
    (folder/'boundaries.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in journal))
    output=tmp_path/'report.json'
    result=subprocess.run([sys.executable,str(Path(__file__).with_name('timing_report.py')),
        '--run',str(run),'--output',str(output)],capture_output=True,text=True,timeout=10)
    assert result.returncode==0,result.stderr
    report=json.loads(output.read_text());events=report['native_boundaries']
    native_missing=[r for r in report['missing'] if 'native' in r]
    if variant=='ambiguous':
        assert len(native_missing)==3 and all(e['response'] is None for e in events)
    else:
        assert native_missing==[] and events[0]['caller_host_s']==2.
        if variant=='caller_deadline':assert events[0]['native_completion']=='not_evaluated'
        elif kind=='atlas_ik':assert events[0]['complete'] and events[0]['reason']=='NO_VALID_IK'
        else:assert events[0]['all_valid']
