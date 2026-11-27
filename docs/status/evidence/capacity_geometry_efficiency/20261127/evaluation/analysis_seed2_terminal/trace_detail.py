#!/usr/bin/env python3
"""Read the captured response only; retain phase and branch-stop details."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import sys
import time
import traceback
import zipfile

sys.dont_write_bytecode = True
from analyze_terminal import account
from rclpy.serialization import deserialize_message
from luggage_msgs.srv import PrepareJointOperationV2

HERE = Path(__file__).resolve().parent


def sha(raw):
    return hashlib.sha256(raw).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', default='trace_detail.json')
    parser.add_argument('--attempt', default='attempt_detail_01.json')
    args = parser.parse_args()
    output, attempt = HERE/args.output, HERE/args.attempt
    assert output.parent == attempt.parent == HERE and not output.exists() and not attempt.exists()
    began = time.monotonic()
    log = dict(status='running', command=sys.argv, inputs={})
    try:
        for name in ('trace_detail.py', 'analyze_terminal.py', 'capture.json', 'driver_manifest.json', 'boundaries.jsonl', 'payloads.zip', 'result.json'):
            log['inputs'][name] = sha((HERE/name).read_bytes())
        driver = json.loads((HERE/'driver_manifest.json').read_bytes())
        result = json.loads((HERE/'result.json').read_bytes())
        rows = [json.loads(line) for line in (HERE/'boundaries.jsonl').read_bytes().splitlines()]
        archive = zipfile.ZipFile(HERE/'payloads.zip')
        def raw(row):
            value = archive.read('objects/'+row['sha256'])
            assert sha(value) == row['sha256'] and len(value) == row['bytes']
            return value
        response_row = next(row for row in driver['records'] if row['file'].endswith('_prepare_response.cdr'))
        response = deserialize_message(raw(response_row), PrepareJointOperationV2.Response)
        trace = json.loads(response.trace_json)
        selected = lambda tag: [row for row in trace if row[0] == tag]
        reasons = ('CARRY_CONNECTION_MISS', 'ALIGN_CONNECTION_MISS', 'CANDIDATE_BRANCH_CAP', 'PHASE_BRANCH_CAP', 'SUCCESSFUL_PATH_MISS')
        branch_rows = [row for row in trace if len(row) > 1 and isinstance(row[1], str) and row[1] in reasons]
        phases = selected('search_phase')
        finished = selected('search_finished')[0][1]
        stage_intervals = [row for row in trace if row[0] == 'timing_interval']
        stage_names = ('candidate_scenes', 'candidate_prefilter', 'carry_connection')
        phase_summary = []
        for index, phase in enumerate(phases):
            begin = phase[2]
            end = phases[index+1][2] if index+1 < len(phases) else finished
            phase_summary.append(dict(phase=phase[1], begin_host_s=begin, end_host_s=end,
                deadline_host_s=phase[3], elapsed_s=end-begin,
                stage_union={name: account([(row[3], row[4]) for row in stage_intervals if row[2] == name], begin, end) for name in stage_names}))
        local = [dict(source=row['file'], **json.loads(raw(row))) for row in rows if row['boundary'] == 'local_terminal']
        detail = dict(schema='seed2-terminal-trace-detail-v1', source_sha256=log['inputs'],
            prepare_response_sha256=response_row['sha256'],
            budget_trace=selected('preparation_budget'), evidence_budget_trace=selected('preparation_evidence_budget'),
            floor_status=selected('floor_search_status'), phase_timing=phase_summary,
            branch_reason_counts=dict(Counter(row[1] for row in branch_rows)), branch_reason_rows=branch_rows,
            prefilter_deferred=selected('candidate_prefilter_deferred'), local_terminal=local,
            final_search_deadline_overrun_s=finished-phases[-1][3],
            first_certificate=None, improvement_period=None,
            first_certificate_basis=dict(incumbent_rows=len(selected('incumbent')),
                score_rows=len(selected('certified_layout_score')),
                improvement_started_rows=len(selected('improvement_started')),
                certification_requests=result['search']['native']['certification']['request']),
            scope='Host monotonic only; branch outcomes are trace records, not new service counts or unreachability certificates.')
        with output.open('x') as stream:
            json.dump(detail, stream, indent=2, sort_keys=True, allow_nan=False)
            stream.write('\n')
        log.update(status='pass', output=output.name, output_sha256=sha(output.read_bytes()))
        print(json.dumps(dict(status='pass', branch_reason_counts=detail['branch_reason_counts'],
            final_search_deadline_overrun_s=detail['final_search_deadline_overrun_s'])))
    except Exception:
        log.update(status='failed', traceback=traceback.format_exc())
        raise
    finally:
        log['analysis_elapsed_host_s'] = time.monotonic()-began
        with attempt.open('x') as stream:
            json.dump(log, stream, indent=2)
            stream.write('\n')


if __name__ == '__main__':
    main()
