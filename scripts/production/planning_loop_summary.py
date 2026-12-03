"""Recompute the frozen 18-unit preparation comparison without replacing runs."""
import argparse
import hashlib
import json
from pathlib import Path
from statistics import median


def summarize(directory):
    results_path = directory / 'results.json'
    units = json.loads(results_path.read_text())['units']
    expected = {(case, repeat, mode) for case in range(3) for repeat in range(3)
                for mode in ('reference', 'deduplicated')}
    actual = [(u['case'], u['round'], u['mode']) for u in units]
    if len(actual) != len(expected) or set(actual) != expected:
        raise ValueError('EXACT_FROZEN_18_UNIT_MATRIX_REQUIRED')
    rows = []
    for unit in units:
        path = directory / unit['label'] / 'manifest.json'
        raw = path.read_bytes()
        digest = hashlib.sha256(raw).hexdigest()
        if digest != unit['manifest_sha256']:
            raise ValueError('UNIT_MANIFEST_HASH_CHANGED:' + unit['label'])
        manifest = json.loads(raw)
        selected = manifest.get('decision_metrics', {}).get('selected', {})
        rows.append(dict(case=unit['case'], round=unit['round'], mode=unit['mode'],
            success=unit['exit_code'] == 0 and manifest.get('success') is True,
            prepare_s=manifest.get('prepare_callback_wall_s'), whole_process_s=unit['wall_s'],
            first_certificate_s=manifest.get('first_certificate_s'),
            layout=selected.get('layout_comparison_key'),
            selected_pose={key: selected.get(key) for key in ('world_translation', 'world_quaternion_xyzw')},
            nominal_motion_s=manifest.get('plan_metrics', {}).get('nominal_sequential_leg_duration_s'),
            memory=manifest.get('memory_metrics'), manifest_sha256=digest,
            all_native_stopped=all(p.get('stopped') for p in manifest.get('processes', []))))
    pairs, cases = [], []
    for case in range(3):
        successful = {mode: [r for r in rows if r['case'] == case and r['mode'] == mode and r['success']]
                      for mode in ('reference', 'deduplicated')}
        complete = all(len(group) == 3 for group in successful.values())
        reductions = []
        for repeat in range(3):
            a, b = [next(r for r in rows if (r['case'], r['round'], r['mode']) ==
                        (case, repeat, mode)) for mode in ('reference', 'deduplicated')]
            comparable = a['success'] and b['success']
            reduction = 1 - b['prepare_s'] / a['prepare_s'] if comparable else None
            if comparable:
                reductions.append(reduction)
            layout = ('not_evaluated' if not comparable else 'equal' if a['layout'] == b['layout']
                      else 'better' if b['layout'] < a['layout'] else 'worse')
            pairs.append(dict(case=case, round=repeat, reference_s=a['prepare_s'],
                deduplicated_s=b['prepare_s'], reduction=reduction, layout=layout))
        medians = {mode: median(r['prepare_s'] for r in group) if group else None
                   for mode, group in successful.items()}
        cases.append(dict(case=case, both_three_of_three=complete, median_s=medians,
            median_paired_reduction=median(reductions) if complete else None,
            reduction_of_medians=1-medians['deduplicated']/medians['reference'] if complete else None))
    paired = [c['median_paired_reduction'] for c in cases if c['both_three_of_three']]
    measured = median(paired) if len(paired) >= 2 else None
    counts = {mode: sum(r['success'] for r in rows if r['mode'] == mode)
              for mode in ('reference', 'deduplicated')}
    return dict(scope='Complete preparation, no controller or physical execution; smaller layout key wins.',
        results_sha256=hashlib.sha256(results_path.read_bytes()).hexdigest(), rows=rows, pairs=pairs,
        cases=cases, certificate_counts=counts,
        layout_counts={kind: sum(p['layout'] == kind for p in pairs)
                       for kind in ('better', 'equal', 'worse', 'not_evaluated')},
        performance_formula='median_case(median_repeat(1 - B_prepare_s / A_prepare_s)); cases both 3/3 only',
        minimum_cases=2, required_reduction=.20, measured_reduction=measured,
        preparation_numeric_gate=('not_evaluated' if measured is None else 'pass'
            if measured >= .20 and counts['deduplicated'] >= counts['reference'] else 'fail'),
        reliability='AND of these finite units only; no population success-rate inference.',
        production_promotion='not_evaluated: this report does not establish full protocol or live gates',
        all_native_stopped=all(r['all_native_stopped'] for r in rows))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--campaign', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    report = summarize(args.campaign)
    with args.output.open('x') as stream:
        stream.write(json.dumps(report, indent=2) + '\n')
    print(json.dumps({key: value for key, value in report.items() if key not in ('rows', 'pairs')}, indent=2))


if __name__ == '__main__':
    main()
