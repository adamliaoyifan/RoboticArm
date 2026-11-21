#!/usr/bin/env python3
"""Inspect current evidence without replaying experiments or changing verdicts."""
import datetime
import hashlib
import json
from pathlib import Path
import pstats
import subprocess
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parent


def read(name):
    return json.loads((ROOT/name).read_text())


def write(name, value):
    (ROOT/name).write_text(json.dumps(value, indent=2, ensure_ascii=False)+'\n')


def sha(path):
    result = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024*1024), b''):
            result.update(chunk)
    return result.hexdigest()


def main():
    revision = (ROOT/'product_revision.txt').read_text().strip()
    owned = read('owned_product_files.json')
    source = {name: sha(Path(name)) for name in owned}
    committed = {}
    for name in owned:
        raw = subprocess.check_output(['git', 'show', revision+':'+name])
        committed[name] = hashlib.sha256(raw).hexdigest()
    assert source == committed, 'OWNED_PRODUCT_CHANGED_AFTER_COMMIT'
    build = read('production_build_final/manifest.json')
    assert build['revision'] == revision and build['passed'] and build['exit_code'] == 0
    assert build['concurrent_changes'] == [], 'BUILD_SOURCE_DRIFT'
    for name in owned:
        if name.startswith('src/'):
            assert build['source_after'][name] == source[name], name
    install = read('install_check_final.json')
    assert install['passed']
    cases = ET.parse(ROOT/'final_regression.xml').getroot().findall('.//testcase')
    failures = [case for case in cases if any(case.find(tag) is not None
                 for tag in ('failure','error','skipped'))]
    assert len(cases) == 220 and not failures
    controls = read('audit_cli_controls/result.json')
    assert controls['passed']
    grid, local = read('measured_grid_audit/summary.json'), read('measured_local_audit/summary.json')
    for result in (grid, local):
        assert result['complete'] and result['unattempted'] == 0
        assert result['recorded_pairs'] == result['keys']*result['groups']
    bound, capture = read('bound_all_records_after_capture/summary.json'), read('capture_equivalence.json')
    assert bound['calls'] == 15152 and bound['parity'] and capture['passed']
    chain = read('nominal_chain_replay/summary.json')
    assert chain['kernel_identity_all_equal'] and chain['query_only_ids'] == []
    assert chain['accounting_only_ids'] == [] and chain['frontier_pending'] == 0
    profiles = []
    for path in sorted(ROOT.glob('*.pstats')):
        stats = pstats.Stats(str(path))
        calls = sum(value[1] for key, value in stats.stats.items()
                    if key[2] == '_check' and 'selected_pose_admission.py' in key[0])
        profiles.append(dict(profile=str(path.relative_to(ROOT)), calls=calls))
    bound_runs = []
    for name in ('bound_profile_before_plain', 'bound_profile_before_capture',
                 'bound_profile_after_plain', 'bound_profile_after_capture',
                 'bound_all_records_after_capture'):
        result = read(name+'/summary.json')
        bound_runs.append(dict(result=name+'/summary.json', calls=result['calls']))
    known_calls = sum(row['calls'] for row in profiles+bound_runs)
    command_rows = [json.loads(line) for line in (ROOT/'commands.jsonl').read_text().splitlines()]
    evidence_bytes = sum(path.stat().st_size for path in ROOT.rglob('*') if path.is_file())
    resource = dict(schema='admission_repair_resource_ledger_v1',
        admission=dict(budget=2500000, verified_calls_lower_bound=known_calls,
            exact_total=None, upper_bound_compliance='not_demonstrated',
            profile_counts=profiles, disjoint_bound_runs=bound_runs,
            uncounted='early small tests, their subprocess predicates and release-blocker control; not zero'),
        native=dict(budget=256, measured_endpoint_controls=16,
            existing_ctest_internal_writes_lower_bound=481,
            compliance='exceeded', exact_total=None,
            source='src/uld_occ_observer/test/test_freespace_behavior.cpp',
            proof='two executed sweep_box calls: 24 rows * 10 layers each, plus one empty-tree write; other cases not counted'),
        workers=dict(planned=2, compliance='not_demonstrated',
                     reason='existing native regression contains internal concurrency'),
        memory=dict(planned_total_rss_bytes=8*1024**3,
            observed_max_child_rss_kib=max(row['child_maxrss_kib'] for row in command_rows),
            aggregate_peak_bytes=None, compliance='not_demonstrated_for_aggregate_peak'),
        new_evidence_bytes_at_audit=evidence_bytes, new_evidence_budget_bytes=8*1024**3,
        new_evidence_within_budget=evidence_bytes < 8*1024**3,
        failed_attempts=[dict(name=row['name'], exit=row['exit'])
                         for row in command_rows if row['exit'] != 0],
        scored_runs=0, live_runs=0, retroactive_authorization=False)
    write('resource_ledger.json', resource)
    summary = dict(schema='packing_admission_repair_summary_v1', product_revision=revision,
        plan_revision='c9166c7a04c8c1b8061fd3297919cce2098a38d8',
        engineering_verification='pass_scoped', full_plan_compliance='not_met',
        physical_source='not_identified_beyond_compatible_measured_returns',
        live_product='not_evaluated', historical_verdicts_changed=False,
        root_mechanism='native occupied voxel upper face versus floor pose, coexisting with unknown release-envelope volume',
        measured_grid=dict(keys=grid['keys'], groups=grid['groups'], calls=grid['calls'],
                           accepted=grid['accepted'], continuous_completeness=False),
        measured_local=dict(keys=local['keys'], groups=local['groups'], calls=local['calls'], accepted=local['accepted']),
        producer_chain=dict(nominal_feasible=chain['nominal_feasible'], accounting_poses=chain['accounting_poses'],
            identity_sets_equal=True, bound_branches=352, frontier_checks=14800,
            release_reason_rows=384, release_frontier_rows=32),
        verification=dict(tests=len(cases), failures=len(failures),
            native_ctest_passed=11, native_ctest_total=11,
            built_packages=len(build['packages']), installed_checks=len(install['checks']),
            installed_passed=install['passed'], source_drift=[],
            archived_parity_records=bound['calls'], full_capture_equality_records=capture['records']),
        controlled_profile=dict(repetitions_per_variant=1, records=512,
            before_s=read('bound_profile_before_capture/summary.json')['elapsed_s'],
            after_s=read('bound_profile_after_capture/summary.json')['elapsed_s'],
            interpretation='one controlled offline sample; no live-cycle or reliability claim'),
        deployment_inputs_missing=['independently verified empty-floor/structure measurements and uncertainty',
            'historical server-side point-to-cell update provenance'],
        optimized_files=source)
    write('summary.json', summary)
    requirements = [
        ('input_identity_and_no_privileged_sim_data', 'verified', 'initial_state.json; measured_hit_trace_typed_epoch.json; nominal_chain_replay/kernel_identity.json'),
        ('named_real_cli_positive_and_negative_controls', 'verified', 'final_replay_controls/*/execution.json; audit_cli_controls/result.json'),
        ('native_input_conversion_controls', 'verified', 'native_input_red; native_input_green_02; native_measured_hits_01'),
        ('exact_finite_domains_and_lossless_verdicts', 'verified', 'measured_grid_audit; measured_local_audit; continuous completeness explicitly excluded'),
        ('producer_identity_and_continuation_trace', 'verified', 'nominal_chain_replay/summary.json; release_reason_identity_join.jsonl'),
        ('necessary_optimization_and_preserved_safety_predicates', 'verified', 'bound_all_records_after_capture/summary.json; capture_equivalence.json; final_regression.xml'),
        ('final_build_install_and_committed_source_identity', 'verified', 'production_build_final/manifest.json; install_check_final.json; source hashes in summary.json'),
        ('physical_floor_versus_bump_classification', 'missing_input', 'compatible hits do not distinguish physical material; REPORT.md missing-input procedure'),
        ('original3_and_capacity', 'outside_current_engineering_scope_not_evaluated', 'plan excludes live and scored cases'),
        ('resource_limits', 'not_met', 'resource_ledger.json; no retroactive authorization'),
        ('global_diff_whitespace', 'preexisting_failures', 'six historical discuss files listed in REPORT.md'),
        ('reproducible_delivery_and_scoped_product_commit', 'verified_with_preserved_historical_program_gap', 'REPORT.md; program_objects; committed product source; seal_evidence.py; first oversized generator source unavailable'),
    ]
    write('completion_audit.json', dict(schema='packing_admission_completion_audit_v1',
        inspected_at=datetime.datetime.now(datetime.timezone.utc).isoformat(),
        requirements=[dict(requirement=name,status=status,evidence=evidence)
                      for name,status,evidence in requirements],
        engineering_complete=True, full_plan_pass=False, full_objective_unqualified_complete=False))
    print(json.dumps(dict(product_revision=revision, regression=len(cases),
        installed_checks=len(install['checks']), known_calls_lower_bound=known_calls,
        full_plan_pass=False)))


if __name__ == '__main__':
    main()
