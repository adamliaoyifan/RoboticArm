#!/usr/bin/env python3
"""Continue only never-started rows after a frozen replay owner's time stop.

Completed failures count as attempts. No row is retried or replaced. The prior
run, its raw boundaries and verdicts remain immutable and linked by hash.
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import time
import yaml
from ament_index_python.packages import get_package_prefix,get_package_share_directory
from luggage_planning.eval.archived_search_inputs import load_index,candidates_for
from joint_search_replay import native_backend,trial


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('index','prior','source-identity','output'):parser.add_argument('--'+name,type=Path,required=True)
    parser.add_argument('--wall-time-s',type=float,required=True);parser.add_argument('--domain',type=int,default=176)
    args=parser.parse_args();prior=json.loads((args.prior/'summary.json').read_bytes())
    if prior.get('stop_reason')!='OWNER_TIME_OR_RESOURCE_LIMIT':raise ValueError('ONLY_DECLARED_OWNER_STOP_CAN_CONTINUE')
    if sha(args.index/'manifest.json')!=prior['index_sha256']:raise ValueError('REPLAY_INPUT_INDEX_CHANGED')
    for path,digest in json.loads(args.source_identity.read_bytes())['files'].items():
        if sha(path)!=digest:raise ValueError('FROZEN_REPLAY_INSTALL_OR_SCRIPT_CHANGED:'+path)
    native=json.loads((args.prior/'native/manifest.json').read_bytes())
    if native['exit_codes']!=[0,0,0] or not native['worker_joined']:raise ValueError('PRIOR_NATIVE_TEARDOWN_UNPROVEN')
    binaries=Path(get_package_prefix('luggage_planning'))/'lib/luggage_planning'
    for name,digest in native['executable_sha256'].items():
        if sha(binaries/name)!=digest:raise ValueError('FROZEN_NATIVE_BINARY_CHANGED')
    completed={(row['repeat'],row['case'],row['mode']) for row in prior['trials']}
    if len(completed)!=len(prior['trials']):raise ValueError('DUPLICATE_PRIOR_ATTEMPT')
    args.output.mkdir(parents=True,exist_ok=False)
    result=dict(scope=prior['scope'],prior=str(args.prior),prior_summary_sha256=sha(args.prior/'summary.json'),
        source_identity_sha256=sha(args.source_identity),index_sha256=prior['index_sha256'],trials=[],
        resumed_native_processes=True,retried_completed_rows=0,full_prepare_pipeline='not_evaluated',
        capacity='not_evaluated',performance='not_evaluated')
    def save():(args.output/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
    save();index=load_index(args.index);by_id={row['case_id']:row for row in index['cases']}
    cases=[by_id[name] for name in prior['selected_cases']]
    scene=yaml.safe_load((Path(get_package_share_directory('luggage_description'))/'config/scene_tf_deploy_update.yaml').read_bytes())
    deadline=time.monotonic()+args.wall_time_s
    with native_backend(Path(cases[0]['run']),args.output/'native',args.domain) as (node,model,xml,srdf,launch):
        for repeat in range(prior['rounds']):
            for case in cases:
                for mode in (('legacy','shared','joint') if repeat%2==0 else ('joint','shared','legacy')):
                    if (repeat,case['case_id'],mode) in completed:continue
                    if time.monotonic()+case['budget_s']>deadline or shutil.disk_usage(args.output).free<148*1024**3:
                        result['stop_reason']='OWNER_TIME_OR_RESOURCE_LIMIT';save();return
                    began=time.monotonic();inputs=candidates_for(case,limit=prior['candidate_limit'])
                    elapsed=time.monotonic()-began
                    name=str(repeat)+'_'+case['case_id'].replace(':','_')+'_'+mode
                    print('BEGIN',name,flush=True)
                    row=trial(node,model,launch,inputs,mode,args.output/name,case['budget_s'],scene,xml,srdf)
                    row.update(case=case['case_id'],repeat=repeat,input_reconstruction_wall_s=elapsed)
                    result['trials'].append(row);save();print('END',name,row['status'],row['total_wall_s'],flush=True)
        result['stop_reason']='DECLARED_MATRIX_COMPLETE';save()


if __name__=='__main__':main()
