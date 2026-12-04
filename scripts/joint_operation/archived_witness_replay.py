#!/usr/bin/env python3
"""Replay original fixed native certificates; preserve every original identity.

No solver randomness, map substitutions, live mutation or execution authority.
Native collision/sampling verdicts are compared separately from service timing.
"""
import argparse
import hashlib
import json
from pathlib import Path
import threading
import time
from types import SimpleNamespace

from rclpy.serialization import deserialize_message
from luggage_msgs.srv import ValidateRouteV2,PrepareJointOperationV2
from luggage_planning.eval.archived_search_inputs import load_index,checked_bytes
from luggage_planning.joint_operation.prepare_node import JointOperationPrepareNode
from luggage_planning.joint_operation.adapters import operation_plan_from_message
from luggage_planning.joint_operation.contracts import OperationIdentity
from joint_search_replay import native_backend


def verdict(response):
    return dict(result=response.result,all_valid=response.all_valid,
        request_id=response.request_id,route_digest=response.route_digest,
        scene_digest=response.scene_digest,model_sha256=response.model_sha256,
        legs=[dict(edge_id=leg.edge_id,valid=leg.valid,reason=leg.reason,
                   first_invalid_sample=leg.first_invalid_sample,n_samples=leg.n_samples)
              for leg in response.leg_results])


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--index',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--domain',type=int,default=176)
    args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=False)
    index=load_index(args.index);cases=index['cases'];run=Path(cases[0]['run'])
    report=dict(schema='archived-fixed-witness-replay-v1',native=[],endpoint_fk=[],missing=[],
                scope='fixed original paths and complete private scenes; no execution or capacity claim',
                index_sha256=hashlib.sha256((args.index/'manifest.json').read_bytes()).hexdigest())
    owner=SimpleNamespace(_evidence=str(args.output),_evidence_seq=0,_evidence_bytes=0,
        _request_evidence_bytes=0,budget=SimpleNamespace(evidence_byte_limit=1024**3))
    def record(kind,value):JointOperationPrepareNode._record_owned(owner,kind,value)
    def save():(args.output/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
    save()
    with native_backend(run,args.output/'native',args.domain) as (node,model,*_):
        client=node.create_client(ValidateRouteV2,'/validate_route_v2')
        if not client.wait_for_service(timeout_sec=20.):raise RuntimeError('FIXED_WITNESS_BACKEND_UNAVAILABLE')
        for case in cases:
            response=deserialize_message(checked_bytes(case['response']),PrepareJointOperationV2.Response)
            if response.success:
                message=response.plan
                identity=OperationIdentity(**{name:getattr(message,name) for name in OperationIdentity.__dataclass_fields__})
                plan=operation_plan_from_message(message,identity,message.plan_digest)
                checks={name:model.matches(plan.legs[index].knots[-1].positions,target)
                    for name,index,target in (('pick_contact',1,plan.world_from_pick_tool),
                                             ('place_release',4,plan.world_from_place_tool))}
                report['endpoint_fk'].append(dict(case=case['case_id'],plan_digest=plan.plan_digest,
                    model_sha256=model.model_sha256,checks=checks,passed=all(checks.values()),
                    scope='fixed contact/release endpoint FK with unchanged .002m/.02rad tolerances'))
            pending={}
            for reference in case['fixed_certificates']:
                raw=checked_bytes(reference);kind=reference['row']['boundary']
                if kind=='certification_request':
                    query=deserialize_message(raw,ValidateRouteV2.Request)
                    key=(query.request_id,query.route_digest,query.scene_digest)
                    if key in pending:raise ValueError('AMBIGUOUS_ARCHIVED_CERTIFICATE_REQUEST')
                    pending[key]=(query,reference,raw)
                    continue
                old=deserialize_message(raw,ValidateRouteV2.Response)
                key=(old.request_id,old.route_digest,old.scene_digest)
                if key not in pending:raise ValueError('ARCHIVED_CERTIFICATE_RESPONSE_WITHOUT_REQUEST')
                query,source,original=pending.pop(key)
                row=dict(case=case['case_id'],original_request=source,original_response=reference,
                         original=verdict(old),replay_call_index=len(report['native']))
                report['native'].append(row);save()
                # Same request identity intentionally denotes the same archived
                # input; this separate call index records an actual replay RPC.
                record('fixed_witness_request',original)
                started=time.monotonic();future=client.call_async(query);done=threading.Event()
                future.add_done_callback(lambda _:done.set())
                if not done.wait(30.):
                    row.update(passed=False,reason='REPLAY_CALLER_DEADLINE',wall_s=time.monotonic()-started)
                    save();raise RuntimeError('REPLAY_CALLER_DEADLINE')
                current=future.result();record('fixed_witness_response',current)
                row.update(current=verdict(current),wall_s=time.monotonic()-started,
                           passed=verdict(old)==verdict(current))
                save()
                print(case['case_id'],row['replay_call_index'],row['passed'],flush=True)
            report['missing'].extend(dict(case=case['case_id'],request=value[1]) for value in pending.values())
            if not case['fixed_certificates']:
                report['missing'].append(dict(case=case['case_id'],reason='NO_HISTORICAL_FIXED_CERTIFICATE',
                                              applicability='not_evaluated'))
    compared=bool(report['native']) and all(row.get('passed') for row in report['native'])
    fk=bool(report['endpoint_fk']) and all(row['passed'] for row in report['endpoint_fk'])
    report.update(passed=compared and fk and all(row.get('applicability')=='not_evaluated' for row in report['missing']))
    save();return 0 if report['passed'] else 1


if __name__=='__main__':raise SystemExit(main())
