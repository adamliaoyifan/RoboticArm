#!/usr/bin/env python3
"""Analyze the captured two-box prefix; no scoring, metrics stream or ROS calls."""
import argparse
from collections import Counter
import hashlib
import importlib.util
import json
from pathlib import Path
import sys


def load(path, name):
    spec = importlib.util.spec_from_file_location(name,path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bundle',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    here = Path(__file__).resolve().parent
    base = here.parents[1]
    bundle = json.loads(args.bundle.read_text())
    work = Path(bundle['workspace'])
    sys.path.insert(0,str(work/'scripts/production'))
    helper_path = here.parent/'analysis_prepare/analyze_completed_prepare.py'
    timing = load(helper_path,'prefix_prepare_timing')
    report_path = base/'engineering/campaign_report.py'
    campaign = load(report_path,'prefix_campaign')
    evidence = campaign.Evidence(work)
    evidence.bytes(report_path)
    evidence.bytes(helper_path)
    evidence.bytes(Path(__file__))
    evidence.bytes(args.bundle)
    capture = evidence.json(here/'capture.json')
    for row in capture['sources']:
        if hashlib.sha256(evidence.bytes(row['snapshot'])).hexdigest() != row['sha256']:
            raise ValueError('CAPTURE_SNAPSHOT_CHANGED')
    driver = evidence.json(here/'driver_manifest.json')
    if driver['completed_boxes'][:2] != capture['completed_prefix']:
        raise ValueError('COMPLETED_PREFIX_CHANGED')
    completed = capture['completed_prefix']
    if len(completed) != 2:
        raise ValueError('EXACT_TWO_COMPLETED_PREFIX_REQUIRED')
    run = Path(next(case['evidence'] for case in bundle['cases'] if case['id']=='original3'))
    journal = [json.loads(line) for line in evidence.bytes(here/'prepare_boundaries_prefix.jsonl').splitlines()]
    from luggage_msgs.srv import PrepareJointOperationV2, CheckPreparedOperationV2
    from luggage_description.payload_geometry.transport import geometry_from_message

    def normalized(plan,path):
        return dict(plan_digest=plan.plan_digest,candidate_id=plan.candidate_id,
            request_id=plan.request_id,world_from_settled_box=campaign.pose_record(plan.world_from_settled_box),
            dimensions=list(geometry_from_message(plan.predicted_attachment).measured_dimensions_wdh),
            source=str(path.resolve()))

    preparations, timing_rows = [], []
    digests = {row['plan_digest']:row['index'] for row in completed}
    for row in driver['records']:
        if not row['file'].endswith('_prepare_response.cdr'):
            continue
        response = evidence.record(run/'driver',row,PrepareJointOperationV2.Response)
        if not response.success or response.plan.plan_digest not in digests:
            continue
        requests = [r for r in driver['records'] if r['file'].endswith('_prepare_request.cdr')
                    and r['wall_monotonic'] < row['wall_monotonic']]
        request_row = max(requests,key=lambda r:r['wall_monotonic'])
        request = evidence.record(run/'driver',request_row,PrepareJointOperationV2.Request)
        if request.request_id != response.plan.request_id:
            raise ValueError('PREPARE_IDENTITY_MISMATCH')
        result = timing.summarize(json.loads(response.trace_json),request_row['wall_monotonic'],
            row['wall_monotonic'],response.plan.candidate_id,evidence.records.interval_union)
        stages = [r for r in driver['stages'] if r.get('stage','').endswith('_prepare')
                  and r.get('begin',float('inf')) <= request_row['wall_monotonic']
                  and r.get('begin',0)+r.get('elapsed_s',0) >= row['wall_monotonic']]
        if len(stages) != 1:
            raise ValueError('ENCLOSING_COMPLETED_PREPARE_STAGE_REQUIRED')
        within = [r for r in journal if request_row['wall_monotonic'] <= r['monotonic_ns']/1e9 <= row['wall_monotonic']]
        counts = Counter(r['boundary'] for r in within)
        result['native_journal_counts'] = {kind:{direction:counts[kind+'_'+direction]
            for direction in ('request','response','terminal')} for kind in timing.NATIVE_TYPES}
        if counts['local_request'] != result['native_credit_check']['consumed']:
            raise ValueError('LOCAL_REQUEST_CREDIT_MISMATCH')
        result['prefilter']['journal_counts'] = {k:v for k,v in counts.items() if 'prefilter' in k}
        result.update(index=digests[response.plan.plan_digest],plan_digest=response.plan.plan_digest,
            driver_prepare_stage=stages[0],driver_before_request_s=request_row['wall_monotonic']-stages[0]['begin'],
            driver_after_response_s=stages[0]['begin']+stages[0]['elapsed_s']-row['wall_monotonic'])
        timing_rows.append(result)
        preparations.append(normalized(response.plan,run/'driver'/row['file']))
    issued = []
    for execution in capture['execution']:
        directory = Path(execution['directory'])
        manifest = evidence.json(execution['manifest'])
        for row in manifest['records']:
            if not row['file'].endswith('check_prepared_request.gz'):
                continue
            message = evidence.record(directory,row,CheckPreparedOperationV2.Request)
            if message.plan.plan_digest != execution['plan_digest']:
                raise ValueError('EXECUTION_OWNER_DIGEST_MISMATCH')
            issued.append(normalized(message.plan,directory/row['file']))
    boxes = campaign.bind_completed(completed,preparations,issued)
    from luggage_description.scene_tf_config_utils import load_scene_tf_config, origin_in_world
    from luggage_description.container_geometry import descriptor_from_scene_config
    from luggage_planning.placement_prior.contracts import Transform
    from scipy.spatial.transform import Rotation
    launch = evidence.json(here/'launch.json')
    scene = Path(launch['resolved']['scene_tf_config'])
    if hashlib.sha256(evidence.bytes(scene)).hexdigest() != bundle['protected_files'].get(str(scene)):
        raise ValueError('SCENE_NOT_FROZEN')
    config = load_scene_tf_config(str(scene))
    translation,rpy = origin_in_world(config)
    inverse = Transform(tuple(translation),tuple(Rotation.from_euler('xyz',rpy).as_quat())).inverse()
    layout = campaign.commanded_layout(boxes,descriptor_from_scene_config(config),inverse,evidence)
    # Interpretation source, not a new ranking execution.
    for name in ('placement_frontier.py','compact_layout.py','certified_layout.py','search_schedule.py'):
        evidence.bytes(work/'src/luggage_planning/luggage_planning/joint_operation'/name)
    result = dict(schema='original3-completed-prefix-diagnostic-v1',product_revision=bundle['product_revision'],
        run=str(run),completed_prefix=completed,preparations=timing_rows,layout=layout,
        controls=timing.self_check(evidence.records.interval_union),inputs=evidence.sources,
        scope='First two completed boxes only. Later preparations/executions, raw metrics and simulator GT excluded.',
        gap_interpretation='Layout pair gaps use completed Execute-owner settled targets and measured nominal dimensions. They are not physical settled-mesh distances. Score side_gap has no object owner; cannot be equated to the pair gap.')
    timing.save(args.output,result)
    summary=[]
    for row in timing_rows:
        carry=next(x for x in row['stage_union_accounts'] if x['stage']=='carry_connection')
        summary.append(dict(box=row['index'],driver_prepare_s=row['driver_prepare_stage']['elapsed_s'],
            first_certified_s=row['first_certified_since_request_s'],improvement_search_s=row['improvement_search_s'],
            carry_union_s=carry['windows']['request']['covered_union_s'],incumbents=row['incumbent_updates'],
            certificate_records=row['certified_records_count'],stop=row['search_completion']['terminal_reason'],
            credits=row['search_completion']['consumed'],prefilter=row['prefilter'],
            changed_fields=row['first_to_final_changed_score_fields']))
    print(json.dumps(dict(preparations=summary,pairs=layout['pairs']),indent=2))


if __name__ == '__main__':
    main()
