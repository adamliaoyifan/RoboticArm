#!/usr/bin/env python3
"""Decode only frozen G7 seed0 box4; never create nodes or call a service."""
import collections
import gzip
import hashlib
import json
from pathlib import Path

from luggage_msgs.srv import CheckGraspLocalPaths, PrepareJointOperationV2
from rclpy.serialization import deserialize_message


OUT = Path(__file__).resolve().parent
REPO = next(p for p in OUT.parents if (p / 'docs/agents/INDEX.md').is_file())
G7 = REPO / 'docs/status/evidence/compact_capacity_exploration/20261126/evaluation_g7'
RUN = G7 / 'seed0'
FEASIBILITY = REPO / 'docs/status/evidence/placement_feasibility/20261127'
REQUEST_ID = 'observed-1795719072983757094'
SOURCES = {}


def digest(raw):
    return hashlib.sha256(raw).hexdigest()


def read(path):
    path = Path(path)
    raw = path.read_bytes()
    key = str(path.relative_to(REPO)) if path.is_relative_to(REPO) else str(path)
    SOURCES[key] = dict(bytes=len(raw), sha256=digest(raw))
    return raw


def read_json(path):
    return json.loads(read(path))


def counts(values):
    return dict(sorted(collections.Counter(values).items()))


def distribution(values):
    values = list(values)
    return dict(count=len(values), sum=sum(values), minimum=min(values), maximum=max(values))


def main():
    manifest = read_json(RUN / 'manifest.json')
    driver = read_json(RUN / 'driver/manifest.json')
    inventory = {r['file']: r for r in driver['records']}
    request_path = RUN / 'driver/0642_prepare_request.cdr'
    response_path = RUN / 'driver/0643_prepare_response.cdr'
    raw_request, raw_response = read(request_path), read(response_path)
    assert digest(raw_request) == inventory[request_path.name]['sha256']
    assert digest(raw_response) == inventory[response_path.name]['sha256']
    request = deserialize_message(raw_request, PrepareJointOperationV2.Request)
    response = deserialize_message(raw_response, PrepareJointOperationV2.Response)
    assert request.request_id == REQUEST_ID
    trace = json.loads(response.trace_json)
    assert trace == read_json(RUN / f'driver/prepare_trace_{REQUEST_ID}.json')
    assert response.reason == 'SEARCH_INCOMPLETE' and not response.success

    def rows(name):
        return [r for r in trace if r[0] == name]

    accounting = rows('candidate_accounting')[0][1]
    completion = rows('search_completion')[0][1]
    admissions = {r[1]: r[2] for r in rows('bound_placement_admission')}
    layers = {r[1]: r[2] for r in rows('candidate_scheduled')}
    # Filter the previous multi-case study immediately; inspect no other case rows.
    indexed = [r for r in read_json(FEASIBILITY / 'input_index.json')['cases']
               if r['case'] == 'seed0' and not r['control'] and r['kind'] == 'local']
    targets = [r for r in read_json(FEASIBILITY / 'target_analysis.json')['rows']
               if r['case'] == 'seed0']
    target_by_id = {r['candidate_id']: r for r in targets}
    timing = read_json(G7 / 'audits/seed0/timing.json')
    native = [r for r in timing['native_boundaries']
              if r['request_id'].startswith(REQUEST_ID + ':')]
    boundaries = {r['file']: r for r in map(json.loads,
                  read(RUN / 'runtime/prepare/boundaries.jsonl').splitlines())}
    source_bindings = []
    local_records = []
    for row in indexed:
        candidate_id = row['request_id'][len(REQUEST_ID) + 1:]
        assert row['request_id'].startswith(REQUEST_ID + ':')
        messages = []
        for key, cls in [('request', CheckGraspLocalPaths.Request),
                         ('response', CheckGraspLocalPaths.Response)]:
            path = Path(row[key])
            stored = read(path)
            raw = gzip.decompress(stored)
            boundary = boundaries[path.name]
            assert digest(stored) == boundary['stored_sha256']
            assert digest(raw) == boundary['sha256'] == row[key + '_sha256']
            message = deserialize_message(raw, cls)
            assert message.request_id == row['request_id']
            messages.append(message)
            source_bindings.append(dict(file=str(path.relative_to(REPO)),
                                        compressed_sha256=digest(stored), cdr_sha256=digest(raw)))
        req, res = messages
        assert res.reason == row['reason'] and res.complete == row['complete']
        assert res.elapsed_s == row['elapsed_s'] and req.budget_s == row['budget_s']
        assert json.loads(res.diagnostics_json) == row['diagnostics']
        assert admissions[candidate_id]['accepted'] is True
        target = target_by_id[candidate_id]
        assert target['request'] == row['request']
        local_records.append(dict(
            candidate_id=candidate_id, layer=layers[candidate_id],
            reason=res.reason, complete=res.complete, budget_s=req.budget_s,
            snapshot_id=req.snapshot_id, model_sha256=req.model_sha256,
            box_wdh=list(req.box_wdh),
            geometry_digest=admissions[candidate_id]['geometry_digest'],
            elapsed_s=res.elapsed_s, pick_branches=len(res.pick_branches),
            place_branches=len(res.place_branches),
            collision_phases=sorted({s['phase'] for s in row['diagnostics']['collision_samples']}),
            phase_counts=row['diagnostics']['phase_counts'],
            entry_intersections=row['geometry']['entry']['strict_intersections'],
            contact_intersections=target['contact_intersections'],
            release_atlas=target['release_atlas'], entry_atlas=target['entry_atlas'],
            request_cdr_sha256=row['request_sha256'], response_cdr_sha256=row['response_sha256']))
    assert len(local_records) == len(layers) == len(targets) == 44
    assert {r['candidate_id'] for r in local_records} == set(layers)
    native_kinds = counts(r['kind'] for r in native)
    assert native_kinds == {'atlas_ik': 116, 'local': 44}
    assert all(r['place_branches'] == 0 for r in local_records)
    assert all(r['pick_branches'] == 2 for r in local_records)
    assert all((r['phase_counts'].get('place_contact.checks', 0) > 0) == (r['layer'] == 'upper')
               for r in local_records)
    assert not any(r[0] in {'timed_legs', 'incumbent', 'certified_hull_boundary_voxels'} for r in trace)
    timings = collections.defaultdict(list)
    for row in rows('timing'):
        timings[row[1] + ':' + row[2]].append(row[3])
    evidence = rows('preparation_search_evidence')[0][1]
    terminal_stage = next(r for r in driver['stages'] if r['stage'] == 'box4_prepare')
    sat = [o['envelope_sat_margin_m'] for r in local_records for o in r['contact_intersections']]
    summary = dict(
        schema='g7-seed0-terminal-read-only-v1', scope='G7 seed0 fourth-box terminal only',
        source_revision=manifest['revision'], source_dirty=manifest['dirty'],
        request_id=REQUEST_ID, response_source=str(response_path.relative_to(REPO)),
        source_sha256=digest(raw_response), completed_boxes=len(driver['completed_boxes']),
        comparison_inputs=dict(
            observation_id=request.observation_id, generation=request.generation,
            geometry_hash=request.geometry_hash, expected_map_revision=request.expected_map_revision,
            expected_map_epoch=request.expected_map_epoch, expected_model_sha256=request.expected_model_sha256,
            start_joints=list(request.start_joints), candidate_limit=request.candidate_limit,
            budget_s=request.budget_s, placement_task_mode=request.placement_task_mode,
            detection_id=request.detection.id, detection_frame=request.detection.header.frame_id,
            detected_dimensions_wdh=[request.detection.width, request.detection.depth, request.detection.height],
            local_snapshot_ids=sorted({r['snapshot_id'] for r in local_records}),
            local_model_sha256=sorted({r['model_sha256'] for r in local_records})),
        terminal=dict(reason=response.reason, success=response.success, response_elapsed_s=response.elapsed_s,
                      driver_stage=terminal_stage, operation_budgets=manifest['operation_budgets'],
                      preparation_budget=rows('preparation_budget'), completion=completion,
                      search_finished=rows('search_finished'),
                      outstanding_rpc_at_response=rows('outstanding_rpc_at_response')),
        candidates=dict(accounting={k: v for k, v in accounting.items()
                                    if k not in {'positions', 'branches', 'native_failures'}},
                        admission_reasons=counts(r[2].get('reason') or 'accepted' for r in rows('bound_placement_admission')),
                        scheduled_layers=counts(layers.values()), search_evidence=evidence),
        native=dict(kind_counts=native_kinds, kind_reason_counts=counts(r['kind'] + ':' + r['reason'] for r in native),
                    local_complete=counts(str(r['complete']) for r in local_records),
                    local_budget_s=counts(str(r['budget_s']) for r in local_records),
                    local_elapsed_s=distribution(r['elapsed_s'] for r in local_records),
                    local_collision_phases=counts(','.join(r['collision_phases']) for r in local_records),
                    terminal_place_stage_counts={'place_entry': 29, 'place_contact': 15},
                    connection_calls=0, certification_witnesses=0,
                    zero_scope='Not reached: every local candidate has zero place branches; no successful plan issued.'),
        fixed_target_geometry=dict(
            contact_envelope_intersection_candidates=sum(bool(r['contact_intersections']) for r in local_records),
            entry_envelope_intersection_candidates=sum(bool(r['entry_intersections']) for r in local_records),
            nominal_current_payload_intersection_candidates=sum(any(o['nominal_sat_margin_m'] > 1e-8 for o in r['contact_intersections']) for r in local_records),
            envelope_sat_margin_m=distribution(sat),
            acm_allowed_pairs=sum(o['payload_collision_allowed'] for r in local_records for o in r['contact_intersections']),
            atlas_release_entry=counts(r['release_atlas']['reason'] + '->' + r['entry_atlas']['reason'] for r in local_records),
            interpretation='Exact retained-model targets only; not physical collisions or continuous-space impossibility.'),
        timing_by_scope_stage_s={k: distribution(v) for k, v in sorted(timings.items())},
        checks=dict(terminal_cdr_manifest_sha=True, trace_equals_cdr=True,
                    local_cdr_sha_pairs_verified=44, exact_candidate_join_count=44,
                    no_services_or_nodes_started=True, no_new_scored_run=True))
    (OUT / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    (OUT / 'local_candidates.json').write_text(json.dumps(local_records, indent=2) + '\n')
    (OUT / 'source_bindings.json').write_text(json.dumps(source_bindings, indent=2) + '\n')
    read(FEASIBILITY / 'REPORT.md')
    frozen_source = Path('/tmp/elfin-compact-capacity-20261126/src/luggage_planning/luggage_planning/joint_operation')
    for name in ('preparation.py', 'search_schedule.py'):
        read(frozen_source / name)
    read(Path(__file__))
    (OUT / 'sourceSHA.json').write_text(json.dumps(SOURCES, indent=2, sort_keys=True) + '\n')
    print(json.dumps(dict(result='PASS', terminal=completion['terminal_reason'],
                         candidates=len(local_records), native=native_kinds,
                         response_elapsed_s=response.elapsed_s, local_elapsed_s=summary['native']['local_elapsed_s'])))


if __name__ == '__main__':
    main()
