"""Aggregate completed frozen runs without changing their product judgments."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path


def summarize(root):
    sources = {}

    def read(path):
        raw = path.read_bytes()
        sources[str(path)] = hashlib.sha256(raw).hexdigest()
        return json.loads(raw)

    cases = []
    for name in ('coverage1', 'original3', 'seed0', 'seed1', 'seed2'):
        run = root / 'evaluation_g7' / name
        manifest = run / 'manifest.json'
        if not manifest.exists():
            cases.append(dict(case=name, status='not_evaluated'))
            continue
        owner = read(manifest)
        driver = read(run / 'driver/manifest.json')
        if not owner.get('finished_monotonic_ns'):
            cases.append(dict(case=name, status='running'))
            continue
        audit = root / 'evaluation_g7/audits' / name / 'timing.json'
        timing = read(audit) if audit.exists() else None
        native_path = root / 'comparison' / ('g7_' + name + '_timing_summary.json')
        native = read(native_path)['native'] if native_path.exists() else None
        layout_path = root / 'comparison' / ('g7_' + name + '_layout') / 'metrics.json'
        layout = read(layout_path) if layout_path.exists() else None
        stages = [{k: s.get(k) for k in ('stage', 'outcome', 'elapsed_s', 'reason')}
                  for s in driver['stages']]
        searches = []
        for preparation in (timing or {}).get('preparation', []):
            search = preparation.get('search') or {}
            completion = search.get('search_completion') or {}
            searches.append(dict(success=preparation['success'], reason=preparation['reason'],
                first_solution_s=search.get('first_solution_s'),
                improvement_s=search.get('improvement_s'),
                terminal_reason=completion.get('terminal_reason'),
                floor_search_incomplete=completion.get('floor_search_incomplete'),
                limits=completion.get('limits'), consumed=completion.get('consumed'),
                remaining=completion.get('remaining')))
        terminal_calls = None
        refused = [s for s in driver['stages']
                   if s['stage'].endswith('_prepare') and s.get('outcome') == 'refused']
        if timing and refused:
            stage = refused[-1]
            begin = stage['begin'] * 1e9
            end = (stage['begin'] + stage['elapsed_s']) * 1e9
            submitted = [r for r in timing['native_boundaries']
                         if begin <= r['start_monotonic_ns'] <= end]
            terminal_calls = dict(stage=stage['stage'],
                scope='Calls submitted inside refused prepare interval; not unique candidates or branches.',
                kinds={kind: dict(Counter(str(r.get('reason')) for r in submitted
                                         if r['kind'] == kind))
                       for kind in sorted({r['kind'] for r in submitted})})
        cases.append(dict(case=name, status='finished', product_outcome=owner['outcome'],
            completed_boxes=len(driver['completed_boxes']),
            stop_classification=driver.get('stop_classification'), reason=driver.get('reason'),
            capture_complete=owner.get('capture_complete'), missing=owner.get('missing'),
            residuals_after=owner.get('residuals_after'),
            reference_complete=owner.get('reference_audit', {}).get('complete'),
            timing_coverage=(timing or {}).get('coverage', 'not_evaluated'),
            run_host_s=(owner['finished_monotonic_ns']-owner['started_monotonic_ns'])/1e9,
            stages=stages, searches=searches, native=native,
            terminal_prepare_calls=terminal_calls, layout=layout))
    return dict(scope=__doc__, cases=cases, source_sha256=sources,
        interpretation='Finite completed prefixes under frozen policy, inputs and budgets; '
                       'not physical capacity, reliability, or isolated policy-improvement proof.',
        physical_maximum='not_evaluated', success_rate='not_evaluated',
        timing_note='Native child intervals overlap prepare; never add them to parent durations.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = summarize(args.root)
    with args.output.open('x') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write('\n')
    print(json.dumps([{k: c.get(k) for k in ('case', 'status', 'completed_boxes',
                                             'product_outcome', 'stop_classification')}
                      for c in result['cases']]))
