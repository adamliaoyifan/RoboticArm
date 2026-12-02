"""Recount the historical binding ledger and replay actual-layer credit grants.

The credit control deliberately models a failed first attempt consuming one
native and one branch credit per position. It is not an IK/motion replay. The
full preparation matrix separately exercises native motion and certification.
"""
import argparse
from collections import Counter
import gzip
import hashlib
import json
from pathlib import Path


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prepare',type=Path,required=True)
    parser.add_argument('--response-index',type=int,default=1)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    from rclpy.serialization import deserialize_message
    from luggage_msgs.srv import PrepareJointOperationV2
    from luggage_planning.joint_operation.layer_budget_schedule import LayerBudgetSchedule
    from luggage_planning.joint_operation.position_batches import PositionOptions
    from luggage_planning.placement_prior.contracts import Transform
    rows=[json.loads(line) for line in (args.prepare/'boundaries.jsonl').read_text().splitlines()]
    row=[r for r in rows if r['boundary']=='prepare_response'][args.response_index]
    raw=gzip.decompress((args.prepare/row['file']).read_bytes())
    if hashlib.sha256(raw).hexdigest()!=row['sha256']:
        raise ValueError('ORIGINAL_RESPONSE_HASH_MISMATCH')
    trace=json.loads(deserialize_message(raw,PrepareJointOperationV2.Response).trace_json)
    ledger=next(r[1] for r in trace if r[0]=='candidate_accounting')
    counts=Counter(r['status'] for r in ledger['branches'].values())
    if dict(counts)!=ledger['branch_status_counts'] or sum(counts.values())!=227:
        raise ValueError('HISTORICAL_227_BINDING_ACCOUNTING_CHANGED')
    admissions={r[1]:r[2] for r in trace if r[0]=='bound_placement_admission'}
    upper={key:value for key,value in admissions.items() if value.get('accepted')
           and value['bottom_z_floor_relative_container_m']>1e-9}
    if len(upper)!=18 or any(ledger['branches'][key]['status']!='admitted_not_materialized' for key in upper):
        raise ValueError('HISTORICAL_18_UPPER_BINDING_CONTROL_CHANGED')
    # Actual precise poses are retained. Do not merge nearby coordinates or
    # graft a successful motion branch onto these historical admissions.
    positions={}
    for order,(key,detail) in enumerate(upper.items()):
        record=detail['admission_inputs']['settled_box_pose_container']
        pose=Transform(tuple(record['translation']),tuple(record['quaternion_xyzw']))
        identity=(pose.translation,pose.quaternion_xyzw)
        positions.setdefault(identity,dict(pose=pose,bindings=[],order=order))['bindings'].append(key)
    clock=[0.]
    schedule=LayerBudgetSchedule(began=0.,planning_deadline=1200.,clock=lambda:clock[0],
                                cancelled=lambda:False,trace=[])
    schedule.configure(slots=32,native=64,branches=32,upper_present=True)
    for resource,number in [('slots',25),('native',51),('branches',25)]:
        for _ in range(number):
            if not schedule.take(resource,layer='floor'):raise AssertionError('floor cap before reserve')
        if schedule.take(resource,layer='floor'):raise AssertionError('floor spent upper reserve')
    pending=[PositionOptions(identity,(value['order'],),value['order'],layer='upper')
             for identity,value in positions.items()]
    grants=[]
    while pending:
        selected=schedule.select_positions(pending,exhausted=True)[:8]
        if not selected:break
        for position in selected:
            item=positions[position.key]
            with schedule.for_position(position):
                if not schedule.admit_pose(item['pose']):raise AssertionError('selected position lost slot')
                if not schedule.take('native') or not schedule.take('branches'):raise AssertionError('lost grant')
            grants.append(dict(position=list(position.key),bindings=item['bindings']))
            pending.remove(position)
    granted={key for row in grants for key in row['bindings']}
    batches=[r[2] for r in trace if r[0]=='position_batch']
    result=dict(schema='canonical-candidate-credit-replay-v1',
        input=dict(path=str(args.prepare/row['file']),raw_sha256=row['sha256']),
        scope='Recorded 227-binding recount plus controlled credit replay; no new native feasibility claim',
        original=dict(binding_counts=dict(counts),upper_count=len(upper),batches=len(batches),
            selected_positions=sum(r['positions'] for r in batches),
            selected_z=sorted({p['key'][0][2] for r in batches for p in r['ordered']})),
        counterfactual=dict(unique_upper_positions=len(positions),grants=grants,schedule=schedule.record(),
            bindings={key:('position_granted' if key in granted else 'credit_exhausted') for key in upper}),
        passed=bool(grants) and schedule.layer_used['floor']==dict(slots=25,native=51,branches=25))
    with args.output.open('x') as output:output.write(json.dumps(result,indent=2)+'\n')
    print(json.dumps(dict(passed=result['passed'],upper_bindings=len(upper),
                         unique_upper_positions=len(positions),granted_positions=len(grants))))
    return 0 if result['passed'] else 1


if __name__=='__main__':raise SystemExit(main())
