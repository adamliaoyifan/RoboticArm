"""Read-only terminal request comparison. No node, RPC, or solver is created."""
import argparse
from collections import Counter, defaultdict
import copy
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import re


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(',', ':'),
                                     allow_nan=False).encode()).hexdigest()


def interval_union(spans):
    merged = []
    for start, end in sorted(spans):
        assert start <= end
        if merged and start <= merged[-1][1]:
            merged[-1][1] = max(merged[-1][1], end)
        else:
            merged.append([start, end])
    return sum(end-start for start, end in merged)


def controls():
    baseline = dict(snapshot_id='snapshot', model_sha256='model', scene_sha256='scene',
                    world_from_tool=dict(translation=[1., 2., 3.], quaternion_xyzw=[0., 0., 0., 1.]),
                    seed_joints=[0.] * 6, pickup_departure=dict(support_object_id=''),
                    support_payload_id='', budget_s=.2)
    assert digest(copy.deepcopy(baseline)) == digest(baseline)
    changed = {}
    for key, value in [('snapshot_id', 'other'), ('model_sha256', 'other'),
                       ('scene_sha256', 'other'), ('budget_s', .1),
                       ('support_payload_id', 'payload'),
                       ('pickup_departure', dict(support_object_id='support')),
                       ('seed_joints', [0., 0., 0., 0., 0., math.tau]),
                       ('world_from_tool', dict(translation=[1., 2., 3.1],
                                               quaternion_xyzw=[0., 0., 0., 1.]))]:
        altered = copy.deepcopy(baseline)
        altered[key] = value
        assert digest(altered) != digest(baseline)
        changed[key] = 'distinct'
    assert interval_union([(1., 3.), (2., 4.), (5., 6.)]) == 4.
    assert interval_union([]) == 0.
    return dict(exact_copy='same', changed=changed, interval_union='overlap and empty pass', count=11)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    here = Path(__file__).resolve().parent
    base = here.parents[1]
    terminal = here.parent / 'analysis_seed0_terminal'
    spec = importlib.util.spec_from_file_location('campaign_report', base / 'engineering/campaign_report.py')
    campaign = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(campaign)
    workspace = Path('/tmp/elfin-capacity-geometry-20261127')
    evidence = campaign.Evidence(str(workspace))
    evidence.bytes(Path(__file__))
    evidence.bytes(base / 'engineering/campaign_report.py')
    capture = evidence.json(terminal / 'capture.json')
    native = evidence.json(terminal / 'native_events.json')
    prior = evidence.json(terminal / 'aperture_inputs.json')
    expected = {row['request_id']: row for row in prior['rows']}
    boundaries = [json.loads(row) for row in evidence.bytes(
        terminal / 'prepare_boundaries_terminal.jsonl').splitlines()]
    by_file = {row['file']: row for row in boundaries}
    from luggage_msgs.srv import RefineSnapshotToolTargetV2
    from rosidl_runtime_py.convert import message_to_ordereddict
    rows = []
    for event in native['events']:
        if event['kind'] != 'aperture_ik':
            continue
        request = evidence.record(Path(capture['run']) / 'runtime/prepare',
                                  by_file[event['request_file']], RefineSnapshotToolTargetV2.Request)
        assert request.request_id == event['request_id']
        assert hashlib.sha256(bytes(request.scene_cdr)).hexdigest() == request.scene_sha256
        fields = dict(snapshot_id=request.snapshot_id, model_sha256=request.model_sha256,
                      scene_sha256=request.scene_sha256,
                      world_from_tool=campaign.pose_record(request.world_from_tool),
                      seed_joints=list(request.seed_joints),
                      pickup_departure=message_to_ordereddict(request.pickup_departure),
                      support_payload_id=request.support_payload_id, budget_s=request.budget_s)
        old = expected[request.request_id]
        assert fields['world_from_tool'] == old['world_from_tool']
        assert fields['seed_joints'] == old['seed_joints']
        parsed = re.search(r':aperture:(\d+):(\d+):(.*):(plane|outside|inside):rpc:\d+$', request.request_id)
        assert parsed is not None
        rows.append(dict(request_id=request.request_id, request_file=event['request_file'],
                         response_file=event['response_file'], request_sha256=event['request_sha256'],
                         response_sha256=event['response_sha256'], candidate_id=event['candidate_id'],
                         carry_id=request.request_id.split(':aperture:')[0], heading=int(parsed[1]),
                         point=int(parsed[2]), seed_name=parsed[3], phase=parsed[4],
                         effective_identity=digest(fields), fields=fields,
                         target_scene_identity=old['target_scene_identity'],
                         success=event['success'], complete=event['complete'], reason=event['reason'],
                         returned_joints=event['returned_joints'], checked_states=event['checked_states'],
                         start=event['start'], end=event['end'], host_s=event['host_s'],
                         service_s=event['service_s']))
    summary = {}
    for phase in ('plane', 'outside', 'inside'):
        selected = [row for row in rows if row['phase'] == phase]
        groups = defaultdict(list)
        for row in selected:
            groups[row['effective_identity']].append(row)
        repeats = [group for group in groups.values() if len(group) > 1]
        summary[phase] = dict(calls=len(selected), unique_effective_inputs=len(groups),
            target_scene_identities=len({row['target_scene_identity'] for row in selected}),
            unique_seeds=len({tuple(row['fields']['seed_joints']) for row in selected}),
            multiplicity_histogram=dict(Counter(map(len, groups.values()))),
            duplicate_memberships=sum(len(group)-1 for group in repeats),
            repeated_success_groups=sum(all(row['success'] for row in group) for group in repeats),
            repeated_failure_groups=sum(all(not row['success'] for row in group) for group in repeats),
            mixed_success_groups=sum(len({row['success'] for row in group}) > 1 for group in repeats),
            repeated_exact_returned_joints_groups=sum(len({tuple(row['returned_joints']) for row in group}) == 1 for group in repeats),
            host_interval_union_s=interval_union([(row['start'], row['end']) for row in selected]),
            service_sum_s=sum(row['service_s'] for row in selected),
            duplicate_later_host_union_s=interval_union([(row['start'], row['end']) for group in repeats for row in group[1:]]),
            duplicate_later_service_sum_s=sum(row['service_s'] for group in repeats for row in group[1:]),
            repeat_groups=[dict(identity=group[0]['effective_identity'],
                                request_ids=[row['request_id'] for row in group],
                                successes=[row['success'] for row in group],
                                checked_states=[row['checked_states'] for row in group]) for group in repeats])
    crossing = defaultdict(dict)
    for row in rows:
        crossing[(row['carry_id'], row['heading'], row['point'], row['seed_name'])][row['phase']] = row
    wasted = [group['inside'] for group in crossing.values()
              if 'outside' in group and not (group['outside']['success'] and group['outside']['complete'])
              and 'inside' in group]
    locals_ = [event for event in native['events'] if event['kind'] == 'local']
    pick_differences = []
    for event in locals_:
        first, second = [branch['outgoing_end'] for branch in event['pick_branches']]
        raw = [b-a for a,b in zip(first, second)]
        wrapped = [(value+math.pi) % math.tau-math.pi for value in raw]
        pick_differences.append(dict(candidate_id=event['candidate_id'], raw_delta=raw,
                                     wrapped_delta=wrapped,
                                     winding_turns=[round(value/math.tau) for value in raw]))
    for relative in ('aperture.py', 'ik.py', 'planner.py', 'local_branch_search.py', 'search_schedule.py', 'preparation.py'):
        evidence.bytes(workspace / 'src/luggage_planning/luggage_planning/joint_operation' / relative)
    evidence.bytes(workspace / 'src/luggage_planning/include/luggage_planning/snapshot_tool_ik.hpp')
    result = dict(schema='search-continuation-request-review-v1', controls=controls(),
                  scope='Archived seed0 box4 only; no solver/RPC; exact field equality excluding request_id only',
                  summary=summary, rows=rows,
                  shared_fields={key: list({json.dumps(row['fields'][key], sort_keys=True) for row in rows})
                                 for key in ('model_sha256', 'budget_s', 'support_payload_id', 'pickup_departure')},
                  unique_request_ids=len({row['request_id'] for row in rows}),
                  unique_carry_ids=len({row['carry_id'] for row in rows}),
                  unique_current_carry_seed_vectors=len({tuple(row['fields']['seed_joints']) for row in rows
                                                        if row['seed_name'] == 'current-carry' and row['phase'] == 'plane'}),
                  after_failed_outside_inside=dict(calls=len(wasted), successes=sum(row['success'] for row in wasted),
                      host_union_s=interval_union([(row['start'], row['end']) for row in wasted]),
                      service_sum_s=sum(row['service_s'] for row in wasted)),
                  pick_branch_differences=pick_differences, inputs=evidence.sources)
    assert len(rows) == 2100
    with args.output.open('x') as stream:
        json.dump(result, stream, indent=2, sort_keys=True)
        stream.write('\n')
    print(json.dumps({key: {field: value for field,value in value.items() if field != 'repeat_groups'}
                      for key,value in summary.items()}, indent=2))
    print(json.dumps(result['after_failed_outside_inside'], indent=2))


if __name__ == '__main__':
    main()
