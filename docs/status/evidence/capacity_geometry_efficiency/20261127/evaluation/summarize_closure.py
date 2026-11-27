#!/usr/bin/env python3
"""Extract closed-case facts; keep reporter completion separate from count targets.

This supplements, and never edits, the frozen reporter or its original verdicts.
Run with an unused output filename to preserve earlier summaries.
"""
import hashlib
import json
import sys
from pathlib import Path


def main():
    root = Path(__file__).resolve().parent
    output = Path(sys.argv[1])
    report = json.loads((root / 'campaign_report.json').read_text())
    cases = []
    for case in report['cases']:
        cases.append({
            key: case[key] for key in (
                'case', 'status', 'completed_boxes', 'product_outcome',
                'stop_classification', 'target_met', 'capture_complete',
                'missing', 'residuals_after', 'run_host_s')
        })
        cases[-1]['timing_coverage'] = case['timing']['status']
        cases[-1]['driver_stage_host_durations'] = [
            {'index': box['index'], **box['driver_stage_host_durations']}
            for box in case['timing']['boxes']
        ]
    sources = [
        'campaign_report.json', 'capacity_report/summary.json',
        'main_owner/result.json', 'capacity_owner/result.json',
        'verify_post.log', 'scene_copy_install/manifest.json',
        'analysis_seed0_terminal/REPORT.md',
        'analysis_seed1_terminal/REPORT.md',
        'analysis_seed2_terminal/REPORT.md',
        'summarize_closure.py',
    ]
    summary = {
        'schema': 'capacity-geometry-closure-v1',
        'task_execution': 'complete' if all(
            c['status'] == 'finished' for c in cases) else 'incomplete',
        'count_target_objective': 'met' if all(
            c['target_met'] for c in cases) else 'not_met',
        'count_flags_do_not_replace_product_capture_timing_gates': True,
        'baseline_counts': report['baseline_counts'],
        'target_counts': report['target_counts'],
        'cases': cases,
        'static_geometry_replacement': 'not_evaluated',
        'physical_maximum': report['physical_maximum'],
        'success_rate': report['success_rate'],
        'scored_revision': '6ca6abfb7f59bf5ce2736a12f3e8851d3dbc7ddd',
        'subsequent_scene_copy_repair': {
            'isolated_revision': 'a8cffcd5bb1bb10ecb1308d5319b2220f8e427a6',
            'mainline_commit': '36702f0b95a3a1c161f2aebb8a3043101ebf7605',
            'installed_verification': 'pass',
            'live_verification': 'not_evaluated',
        },
        'source_sha256': {
            name: hashlib.sha256((root / name).read_bytes()).hexdigest()
            for name in sources
        },
    }
    with output.open('x') as handle:
        json.dump(summary, handle, indent=2, sort_keys=True)
        handle.write('\n')
    print(json.dumps({
        'task_execution': summary['task_execution'],
        'count_target_objective': summary['count_target_objective'],
        'counts': [c['completed_boxes'] for c in cases],
    }))


if __name__ == '__main__':
    main()
