#!/usr/bin/env python3
"""Read completed Prepare evidence only; never rescore or create ROS nodes.

Use the isolated production/run.sh environment. Saved manifest/journal copies
make this analysis reproducible even while the execution owner keeps journaling.
"""
import argparse
from collections import Counter, defaultdict
import hashlib
import json
from pathlib import Path
import sys


SCORE_FIELDS = ('upper_layer', 'support_height_m', 'depth_region',
                'hull_boundary_voxels', 'negative_remaining_rectangle_cells',
                'negative_opening_area_cells', 'fragments',
                'observed_side_gap_m', 'negative_side_alignment_m',
                'wall_gap_m', 'layout_expansion_m2', 'planned_motion_ns', 'candidate_id')
NATIVE_TYPES = ('local', 'connection', 'aperture_ik', 'atlas_ik', 'certification')


def digest(raw):
    return hashlib.sha256(raw).hexdigest()


def save(path, value):
    with path.open('x') as stream:
        json.dump(value, stream, indent=2, allow_nan=False)
        stream.write('\n')


def clipped(intervals, start, end):
    if end < start:
        raise ValueError('reversed analysis window')
    return [(max(start, a), min(end, b)) for a, b in intervals
            if a <= b and min(end, b) > max(start, a)]


def account(intervals, start, end, union):
    if any(b < a for a, b in intervals):
        raise ValueError('reversed recorded interval')
    rows = clipped(intervals, start, end)
    covered = union(rows)
    return dict(window_s=end-start, covered_union_s=covered,
                overlap_s=sum(b-a for a, b in rows)-covered,
                unassigned_s=max(0., end-start-covered))


def score_record(score):
    if len(score) != len(SCORE_FIELDS):
        raise ValueError('unexpected recorded score schema')
    return dict(zip(SCORE_FIELDS, score))


def summarize(trace, request_start, response_end, final_candidate, union):
    by_tag = defaultdict(list)
    for index, row in enumerate(trace):
        by_tag[row[0]].append((index, row))
    def single(tag):
        rows = by_tag[tag]
        if len(rows) != 1:
            raise ValueError('one '+tag+' required')
        return rows[0][1]
    incumbents = [dict(trace_index=index, candidate_id=row[1], score=score_record(row[2]),
                       host_s=row[3], since_request_s=row[3]-request_start)
                  for index, row in by_tag['incumbent']]
    if not incumbents or incumbents[-1]['candidate_id'] != final_candidate:
        raise ValueError('issued candidate does not match final recorded incumbent')
    first = incumbents[0]['host_s']
    search_end = single('search_finished')[1]
    improvement = single('improvement_started')
    if not request_start <= first <= search_end <= response_end:
        raise ValueError('invalid request/certificate/search/response order')
    if [r['host_s'] for r in incumbents] != sorted(r['host_s'] for r in incumbents):
        raise ValueError('incumbent clocks reversed')
    windows = dict(request=(request_start, response_end), before_first=(request_start, first),
                   improvement_search=(first, search_end), after_search=(search_end, response_end),
                   after_final_winner=(incumbents[-1]['host_s'], search_end))
    intervals = [row for _, row in by_tag['timing_interval']]
    stage_groups = defaultdict(list)
    for row in intervals:
        stage_groups[tuple(row[1:3])].append(row)
    stages = []
    for (scope, stage), rows in stage_groups.items():
        times = [(row[3], row[4]) for row in rows]
        stages.append(dict(scope=scope, stage=stage, calls=len(rows),
            outcomes=dict(Counter(row[5] for row in rows)),
            windows={name:account(times, *window, union) for name, window in windows.items()}))
    stages.sort(key=lambda row:-row['windows']['request']['covered_union_s'])
    all_times = [(row[3], row[4]) for row in intervals]
    changes = [{key:dict(first=incumbents[0]['score'][key], final=incumbents[-1]['score'][key],
                        delta=incumbents[-1]['score'][key]-incumbents[0]['score'][key])
                for key in SCORE_FIELDS[:-1]
                if incumbents[0]['score'][key] != incumbents[-1]['score'][key]}]
    completion = single('search_completion')[1]
    accounting = single('candidate_accounting')[1]
    layout = {row[1]:row[2] for _, row in by_tag['placement_layout']}
    certificates = [dict(index=order, trace_index=index, candidate_id=row[1], score=score_record(row[2]))
                    for order, (index, row) in enumerate(by_tag['certified_layout_score'])]
    selections = [dict(trace_index=index, **row[1]) for index, row in by_tag['certified_layout_selection']]
    final_selection = selections[-1]
    if final_selection['winner'] != final_candidate:
        raise ValueError('selection trace disagrees with issued candidate')
    if certificates[final_selection['winner_certificate_index']]['candidate_id'] != final_candidate:
        raise ValueError('selected certificate index disagrees')
    native_credit = completion['consumed']['native']
    scheduled = len(by_tag['candidate_scheduled'])
    local_timing_calls = len(stage_groups.get(('native_planner','local_paths'), []))
    if native_credit != scheduled or native_credit != local_timing_calls:
        raise ValueError('native credits/scheduled/local-path attempts disagree')
    return dict(clock='host monotonic only; no simulation-time conversion',
        request_host_s=response_end-request_start,
        first_certified_since_request_s=first-request_start,
        improvement_search_s=search_end-first,
        first_certified_to_response_s=response_end-first,
        search_end_to_response_s=response_end-search_end,
        final_winner_to_search_end_s=search_end-incumbents[-1]['host_s'],
        improvement_started_host_s=improvement[1], improvement_deadline_host_s=improvement[2],
        improvement_deadline_remaining_at_search_end_s=improvement[2]-search_end,
        windows={name:account(all_times, *window, union) for name, window in windows.items()},
        stage_union_accounts=stages, incumbents=incumbents,
        first_to_final_changed_score_fields=changes[0],
        unchanged_score_fields=[key for key in SCORE_FIELDS[:-1]
            if incumbents[0]['score'][key] == incumbents[-1]['score'][key]],
        certified_records=certificates, selection_records=selections,
        incumbent_updates=len(incumbents), certified_records_count=len(certificates),
        first_layout_hint=layout.get(incumbents[0]['candidate_id']),
        final_layout_hint=layout.get(final_candidate),
        prefilter=dict(attempts=len(stage_groups.get(('candidate_preparation','candidate_prefilter'),[])),
            rejected=len(by_tag['candidate_prefilter_rejected']),
            deferred=len(by_tag['candidate_prefilter_deferred'])),
        search_completion=completion,
        candidate_accounting={key:value for key,value in accounting.items()
            if key not in ('positions','poses','branches')},
        native_credit_check=dict(consumed=native_credit, scheduled=scheduled, local_paths_attempts=local_timing_calls),
        outstanding_rpc_at_response=single('outstanding_rpc_at_response')[1],
        recorded_aperture_ik_outcomes=dict(Counter(row[2] for _,row in by_tag['aperture_ik'])),
        score_interpretation='Recorded ranking values only; no rescoring, physical gap or future capacity measurement.',
        side_gap_semantics='Observed occupied grid faces above candidate bottom; no object/owner identity in this trace. It is not a measured inter-box gap.',
        unknown=['Object identity of the occupied face defining side_gap',
                 'CPU versus blocking/wait decomposition inside carry_connection',
                 'Executed duration or physical packing benefit at analysis time'])


def self_check(union):
    result = account([(0,10),(2,8),(8,12)], 3, 9, union)
    assert result == dict(window_s=6, covered_union_s=6, overlap_s=6, unassigned_s=0)
    assert account([(-5,-1),(20,30)], 0, 10, union)['unassigned_s'] == 10
    try:
        account([(2,1)], 0, 10, union)
    except ValueError:
        pass
    else:
        raise AssertionError('reversed interval accepted')
    return '3 interval accounting controls passed'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workspace', type=Path, required=True)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--manifest', type=Path, required=True)
    parser.add_argument('--boundaries', type=Path, required=True)
    parser.add_argument('--response-file', required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    sys.path.insert(0, str(args.workspace/'scripts/production'))
    from packing_diagnosis import evidence
    controls = self_check(evidence.interval_union)
    manifest_raw = args.manifest.read_bytes()
    manifest = json.loads(manifest_raw)
    response_rows = [row for row in manifest['records'] if row['file'] == args.response_file]
    if len(response_rows) != 1:
        raise ValueError('exactly one selected completed response required')
    response_row = response_rows[0]
    prior = [row for row in manifest['records'] if row['file'].endswith('_prepare_request.cdr')
             and row['wall_monotonic'] < response_row['wall_monotonic']]
    request_row = max(prior, key=lambda row:row['wall_monotonic'])
    request = evidence.driver_message(args.run, request_row)
    response = evidence.driver_message(args.run, response_row)
    if not response.success or response.plan.request_id != request.request_id:
        raise ValueError('successful response/request identity required')
    trace = json.loads(response.trace_json)
    result = summarize(trace, request_row['wall_monotonic'], response_row['wall_monotonic'],
                       response.plan.candidate_id, evidence.interval_union)
    stages = [row for row in manifest['stages'] if row.get('stage')=='prepare'
              and row.get('begin', float('inf')) <= request_row['wall_monotonic']
              and row.get('begin',0)+row.get('elapsed_s',0) >= response_row['wall_monotonic']]
    if len(stages) != 1:
        raise ValueError('one complete enclosing driver prepare stage required')
    stage = stages[0]
    result.update(driver_prepare_stage=stage,
        driver_before_request_s=request_row['wall_monotonic']-stage['begin'],
        driver_after_response_s=stage['begin']+stage['elapsed_s']-response_row['wall_monotonic'])
    journal_raw = args.boundaries.read_bytes()
    journal = [json.loads(line) for line in journal_raw.splitlines()]
    rows = [row for row in journal if request_row['wall_monotonic'] <= row['monotonic_ns']/1e9
            <= response_row['wall_monotonic']]
    counts = Counter(row['boundary'] for row in rows)
    result['native_journal_counts'] = {kind:{direction:counts[kind+'_'+direction]
        for direction in ('request','response','terminal')} for kind in NATIVE_TYPES}
    result['prefilter']['journal_counts'] = {key:value for key,value in counts.items() if 'prefilter' in key}
    if counts['local_request'] != result['native_credit_check']['consumed']:
        raise ValueError('native credit and local request journal counts disagree')
    metadata = [json.loads(evidence.raw_record(args.run/'runtime/prepare',row)) for row in rows
                if row['boundary'] in ('local_candidate_prefilter','local_prefilter')]
    result['prefilter']['metadata_counts'] = dict(Counter(
        'native_submitted='+str(row['native_submitted'])+':'+row['reason'] for row in metadata))
    result['schema'] = 'completed-prepare-diagnostic-v1'
    result['identity'] = dict(request_id=request.request_id, candidate_id=response.plan.candidate_id,
        plan_digest=response.plan.plan_digest, configured_budget_s=request.budget_s,
        response_reason=response.reason, run=str(args.run), workspace=str(args.workspace))
    inputs = {str(args.manifest):digest(manifest_raw),str(args.boundaries):digest(journal_raw),
              str(Path(__file__).resolve()):digest(Path(__file__).read_bytes()),
              str(Path(evidence.__file__)):digest(Path(evidence.__file__).read_bytes())}
    for row in (request_row,response_row):
        inputs[str(args.run/'driver'/row['file'])] = row['sha256']
    for row in rows:
        if row['boundary'] in ('local_candidate_prefilter','local_prefilter'):
            inputs[str(args.run/'runtime/prepare'/row['file'])] = row['stored_sha256']
    for name in ('preparation.py','planner.py','search_schedule.py','placement_frontier.py','compact_layout.py','certified_layout.py'):
        path = args.workspace/'src/luggage_planning/luggage_planning/joint_operation'/name
        inputs[str(path)] = digest(path.read_bytes())
    result.update(inputs=inputs,controls=controls,
        limitations='Prepare-only diagnostic. No full metrics read, score replay, service call or change to frozen evidence.')
    save(args.output,result)
    print(json.dumps({key:result[key] for key in ('first_certified_since_request_s','improvement_search_s',
        'final_winner_to_search_end_s','incumbent_updates','certified_records_count','prefilter','native_credit_check')},indent=2))


if __name__ == '__main__':
    main()
