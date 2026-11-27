#!/usr/bin/env python3
"""Read only static contract/report sources and the closed seed1 manifest.

No product modules, runtime endpoints, case generators, or other case inputs
are loaded. `--check` repeats this bounded capture and compares the result.
"""
import argparse
import ast
import hashlib
import json
from pathlib import Path


def collect(root):
    evidence = root / 'docs/status/evidence/capacity_geometry_efficiency/20261127'
    sources = {}

    def read(path):
        raw = path.read_bytes()
        sources[str(path.relative_to(root))] = hashlib.sha256(raw).hexdigest()
        return raw

    bundle_path = evidence / 'contract/dispatch_bundle.json'
    report_path = evidence / 'engineering/campaign_report.py'
    bundle = json.loads(read(bundle_path))
    report = read(report_path).decode()
    read(root / 'docs/plans/2026-11-27_capacity-geometry-efficiency-cleanup.md')
    # These files are closed seed1 evidence. Never inspect a running case.
    run = json.loads(read(evidence / 'evaluation/seed1/manifest.json'))
    assert run['finished_monotonic_ns'] and run['capture_complete'] is True
    driver = json.loads(read(evidence / 'evaluation/seed1/driver/manifest.json'))
    terminal = evidence / 'evaluation/analysis_seed1_terminal'
    projection = json.loads(read(terminal / 'driver_manifest.json'))
    result = json.loads(read(terminal / 'result.json'))
    read(terminal / 'manifest.json')
    assert projection['source_sha256'] == sources[str((evidence / 'evaluation/seed1/driver/manifest.json').relative_to(root))]

    target_node = next(node.value for node in ast.parse(report).body
                       if isinstance(node, ast.Assign)
                       and any(isinstance(t, ast.Name) and t.id == 'TARGET_COUNTS' for t in node.targets))
    targets = {item.arg: ast.literal_eval(item.value) for item in target_node.keywords}
    protected_report = bundle['protected_files'][str(report_path)]
    report_sha = sources[str(report_path.relative_to(root))]
    assert protected_report == report_sha
    assert targets == bundle['capacity_targets']
    assert driver['reason'] == driver['cycles'][-1]['reason']
    stage = next(row for row in driver['stages'] if row['stage'] == 'box2_prepare')
    assert driver['reason'] == stage['reason'] == result['outer_stage']['reason']
    return dict(
        schema='capacity-closure-static-field-review-v1',
        scope='Static contract/report review plus closed seed1 only; no campaign verdict or other case runtime inputs.',
        product_revision=bundle['product_revision'],
        sources=sources,
        contract=dict(capacity_targets=bundle['capacity_targets'], target_rule=bundle['target_rule'],
                      limits=bundle['limits'], resources=bundle['resources'],
                      scope=bundle['scope'], spatial_geometry_update=bundle['spatial_geometry_update']),
        report=dict(source_sha256=report_sha, protected_sha256=protected_report,
                    target_counts=targets, target_counts_match_contract=True,
                    target_met_semantics='completed_boxes >= per-case target; not an aggregate acceptance verdict',
                    terminal_source_fields=['driver.reason', 'driver.stop_classification'],
                    null_field_validation=False,
                    exit_code_semantics='nonzero only for evidence_invalid cases; zero alone does not establish closure'),
        seed1=dict(
            root_fields={key: driver.get(key) for key in ('outcome', 'reason', 'stop_classification', 'capture_complete', 'replay_possible')},
            root_fields_present={key: key in driver for key in ('reason', 'stop_classification')},
            analysis_projection_fields_present={key: key in projection for key in ('reason', 'stop_classification')},
            cycles=[{key: row.get(key) for key in ('index', 'prefix', 'status', 'reason', 'placed')} for row in driver['cycles']],
            terminal_prepare_stage=stage,
            completed_boxes=driver['completed_boxes'],
            count_target_met=len(driver['completed_boxes']) >= targets['seed1'],
            run_fields={key: run.get(key) for key in ('outcome', 'capture_complete', 'missing', 'residuals_after', 'started_monotonic_ns', 'finished_monotonic_ns')},
            response={key: result['search'][key] for key in ('response_reason', 'response_success', 'request_budget_s', 'response_elapsed_s')},
            search_completion=result['search']['completion'],
            correction='The analysis projection omitted root fields; the original closed driver has non-null reason and stop_classification. Do not infer original absence from projection absence.'),
        checks=dict(source_identity=True, report_target_equality=True,
                    seed1_terminal_reason_consistency=True,
                    campaign_outcome='not_evaluated_by_this_review'))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=Path.cwd())
    parser.add_argument('--check', action='store_true')
    args = parser.parse_args()
    output = Path(__file__).with_name('review.json')
    encoded = json.dumps(collect(args.root.resolve()), indent=2, sort_keys=True, allow_nan=False) + '\n'
    if args.check:
        assert output.read_text() == encoded, 'REVIEW_SOURCE_OR_RESULT_CHANGED'
        print(json.dumps(dict(status='pass', mode='bounded_read_only_recapture', result_sha256=hashlib.sha256(encoded.encode()).hexdigest())))
    else:
        with output.open('x') as stream:
            stream.write(encoded)
        print(json.dumps(dict(status='pass', mode='initial_capture', result_sha256=hashlib.sha256(encoded.encode()).hexdigest())))


if __name__ == '__main__':
    main()
