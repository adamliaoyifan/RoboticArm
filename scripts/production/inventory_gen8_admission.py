#!/usr/bin/env python3
"""Inventory GEN8 requests; never synthesize missing grasp transforms or policy."""
import argparse
from collections import Counter
import gzip
import hashlib
import json
from pathlib import Path


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def inventory(integration_path):
    from rclpy.serialization import deserialize_message
    from luggage_msgs.srv import PrepareJointOperationV2
    integration=json.loads(integration_path.read_text())
    cases=integration['mixed_campaign_owner']['cases']
    requests=[]
    for case in cases:
        directory=Path(case['evidence'])
        raw_dir=directory/'runtime/prepare'
        boundary_path=raw_dir/'boundaries.jsonl'
        boundaries=[json.loads(line) for line in boundary_path.read_text().splitlines()]
        prepared=[r for r in boundaries if r['boundary']=='prepare_request']
        for index,boundary in enumerate(prepared,1):
            request_path=raw_dir/boundary['file']
            stored=request_path.read_bytes()
            raw=gzip.decompress(stored) if boundary.get('encoding')=='gzip' else stored
            if hashlib.sha256(raw).hexdigest()!=boundary['sha256']:
                raise ValueError('ARCHIVED_REQUEST_HASH_MISMATCH')
            request=deserialize_message(raw,PrepareJointOperationV2.Request)
            trace_path=directory/'driver'/('prepare_trace_'+request.request_id+'.json')
            if not trace_path.exists() and index==1:
                trace_path=directory/'driver/prepare_trace.json'
            trace=json.loads(trace_path.read_text())
            branches=[row for row in trace if row[0]=='bound_placement_admission']
            fields=('box_from_conservative_rotation','box_from_conservative_translation',
                'settled_box_pose_container','release_box_pose_container','obstacle_margin_xyz',
                'solver_params','snapshot_sha256','attachment')
            missing={name:sum(name not in row[2].get('admission_inputs',{}) for row in branches)
                     for name in fields}
            next_begin=prepared[index]['monotonic_ns'] if index<len(prepared) else float('inf')
            window=[r for r in boundaries if boundary['monotonic_ns']<=r['monotonic_ns']<next_begin]
            requests.append(dict(case_id=case['id'],index=index,request_id=request.request_id,
                request_file=str(request_path),request_sha256=boundary['sha256'],
                trace_file=str(trace_path),trace_sha256=sha(trace_path),
                geometry_hash=request.geometry_hash,map_revision=request.expected_map_revision,
                map_epoch=request.expected_map_epoch,observation_id=request.observation_id,
                start_joints=list(request.start_joints),budget_s=request.budget_s,
                measured_dimensions_wdh=[request.detection.width,request.detection.depth,request.detection.height],
                admission_branch_count=len(branches),
                distinct_logged_branch_ids=len({row[1] for row in branches}),
                verdict_counts=dict(Counter(row[2]['reason'] or 'accepted' for row in branches)),
                missing_branch_input_counts={k:v for k,v in missing.items() if v},
                retained_upstream_boundary_counts=dict(Counter(r['boundary'] for r in window)),
                admission_replay_status='not_evaluated' if any(missing.values()) else 'ready',
                numeric_comparison_eligible=not any(missing.values()),
                plot_geometry_status='unknown_actual_envelope_axes' if missing['box_from_conservative_rotation'] else 'exact',
                missing_reason='Rejected branch attachment transforms and effective predicate inputs were not serialized; upstream requests alone do not establish them. No current defaults substituted.'))
    return dict(schema='gen8-admission-inventory-v1',integration_file=str(integration_path),
        integration_sha256=sha(integration_path),request_count=len(requests),
        requests=requests,request_counts_by_case=dict(Counter(r['case_id'] for r in requests)),
        admission_branch_count=sum(r['admission_branch_count'] for r in requests),
        historical_admission_parity='not_evaluated',historical_full_preparation_replay='not_evaluated',
        numeric_comparison_eligible_requests=sum(r['numeric_comparison_eligible'] for r in requests),
        caution='Inventory of finite archived evidence; no success-rate or speed claim. Native branch attempts are not inferred from admission branches.')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--integration',required=True,type=Path)
    parser.add_argument('--output',required=True,type=Path)
    args=parser.parse_args()
    result=inventory(args.integration)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(result,sort_keys=True,indent=2)+'\n')
    print(json.dumps({k:result[k] for k in ('request_count','request_counts_by_case',
        'admission_branch_count','numeric_comparison_eligible_requests','historical_admission_parity')}))
    return 0


if __name__=='__main__':
    raise SystemExit(main())
