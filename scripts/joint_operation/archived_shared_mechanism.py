#!/usr/bin/env python3
"""One declared archived cross-placement sharing control, outside timed A/B/C."""
import argparse
import hashlib
import json
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
from luggage_planning.eval.archived_search_inputs import load_index,candidates_for
from luggage_planning.joint_operation.phase_endpoints import build_phase_query
from luggage_planning.joint_operation.search_keys import phase_key
from joint_search_replay import native_backend,trial


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--index',type=Path,required=True);parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--case',default='original3:0');parser.add_argument('--domain',type=int,default=176)
    args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=False)
    index=load_index(args.index);case=next(row for row in index['cases'] if row['case_id']==args.case)
    identity,start,candidates,snapshot,reports=candidates_for(case)
    groups={};pair=None;keys=[]
    for i,candidate in enumerate(candidates):
        query=build_phase_query(candidate,'PICK',request_id='selection-only',budget_s=2.,seed_indices=tuple(range(8)),max_branches=2)
        key=phase_key('same-frozen-request-selection',query);keys.append(key)
        for j in groups.get(key,[]):
            if candidates[j].world_from_settled_box!=candidate.world_from_settled_box:
                pair=(j,i);break
        if pair is not None:break
        groups.setdefault(key,[]).append(i)
    result=dict(case=args.case,selection='first exact PICK input shared by distinct settled placements in original order',
                pair=pair,scope='mechanism control; no timing or capacity benefit claim',
                index_sha256=hashlib.sha256((args.index/'manifest.json').read_bytes()).hexdigest(),
                status='not_evaluated',trials=[])
    def save():(args.output/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
    if pair is None:
        result['reason']='NO_EXACT_CROSS_PLACEMENT_PICK_PAIR';save();return 0
    result['selection_keys']=[keys[i] for i in pair];save()
    inputs=(identity,start,tuple(candidates[i] for i in pair),snapshot,[reports[i] for i in pair])
    scene=yaml.safe_load((Path(get_package_share_directory('luggage_description'))/'config/scene_tf_deploy_update.yaml').read_bytes())
    with native_backend(Path(case['run']),args.output/'native',args.domain) as (node,model,xml,srdf,launch):
        for mode in ('shared','joint'):
            row=trial(node,model,launch,inputs,mode,args.output/mode,case['budget_s'],scene,xml,srdf)
            result['trials'].append(row);save()
    from collections import Counter
    from rclpy.serialization import deserialize_message
    from luggage_msgs.srv import CheckOperationLocalPhaseV1
    from luggage_planning.eval.operation_record_files import boundary_bytes
    actual={};sharing={}
    for mode in ('shared','joint'):
        rows=[json.loads(line) for line in (args.output/mode/'boundaries.jsonl').read_text().splitlines()]
        counts=Counter(row['boundary'] for row in rows)
        phases=Counter(deserialize_message(boundary_bytes(args.output/mode,row),
            CheckOperationLocalPhaseV1.Request).phase for row in rows
            if row['boundary']=='local_phase_local_phase_request')
        trial_result=next(row for row in result['trials'] if row['mode']==mode)
        kinds={row[2]:row[1] for row in trial_result['trace'] if row[0]=='work_registered'}
        hits=Counter(kinds.get(row[1],'unresolved') for row in trial_result['trace'] if row[0]=='shared_valid')
        actual[mode]=dict(boundaries=dict(counts),phase_requests=dict(phases))
        sharing[mode]=dict(hits)
    result['actual_boundary_counts']=actual
    result['shared_witness_kinds']=sharing
    result['status']='evaluated'
    result['passed']=all(row['status']=='PLAN_READY' and row['certified_plans']>=2
        and sharing[row['mode']].get('local_pick',0)>=1 and sharing[row['mode']].get('connection',0)>=1
        and actual[row['mode']]['phase_requests']=={'PICK':1,'PLACE':2} for row in result['trials'])
    save();return 0 if result['passed'] else 1


if __name__=='__main__':raise SystemExit(main())
