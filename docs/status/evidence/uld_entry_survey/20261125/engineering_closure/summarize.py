"""Derive the engineering summary from immutable run artifacts; no rejudgment."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET
root = Path(__file__).resolve().parent
cases = []
for number, revision, analysis in [
    ('01', '27f53afd8b0d52cb816ca23f9f8a2b38dc7e1dc4', 'analysis01'),
    ('02', 'ff7d910ef584b602007d24bd07dcf4c9673a53f7', None),
    ('03', '3a4d9cec6efd0a79e081378edca7acd6f67b611a', 'analysis05')]:
    run = root/f'survey{number}'
    manifest = json.loads((run/'manifest.json').read_bytes())
    rows = [json.loads(path.read_bytes()) for path in sorted((run/'driver').glob('*_entry_survey.json.cdr'))]
    final = next((row for row in rows if row['stage'] == 'final'), None)
    failure = next(row for row in rows if row['stage'] == 'failed')
    case = dict(case='survey'+number, revision=revision, entry='incomplete', reason=failure['reason'],
        survey_wall_s=failure['elapsed_s'], view_results=[row for row in rows if row['stage'] == 'view_result'],
        capture_complete=manifest['capture_complete'], missing=manifest['missing'],
        failure_window=manifest['failure_window']['verdict'], lidar_evidence_complete=manifest['lidar_evidence']['complete'],
        residuals_after=manifest['residuals_after'], product='not_evaluated', product_boxes=0)
    if final:
        coverage = final['coverage']
        case.update(active_count=coverage['active_count'], unconfirmed_count=coverage['unconfirmed_count'],
            confirmed_fraction=1-coverage['unconfirmed_count']/coverage['active_count'],
            source_counts=coverage['source_counts'], final_source=coverage['source'])
    cases.append(case)
tests = {}
for name in ['focused02', 'focused03', 'installed02/tests', 'installed03/tests']:
    tree = ET.parse(root/(name+'.xml')).getroot()
    suites = [tree] if tree.tag == 'testsuite' else tree.findall('testsuite')
    tests[name] = {key: sum(int(s.attrib[key]) for s in suites) for key in ['tests','errors','failures','skipped']}
residual = json.loads((root/'analysis05/residual_views.json').read_bytes())
summary = dict(schema='uld_entry_engineering_result_v1', task_execution='partial_blocked',
    authority='Direct user engineering takeover; no independent acceptance release claimed',
    product_revision=cases[-1]['revision'], cases=cases, tests=tests,
    installed_reproduction=json.loads((root/'installed03_reproduction03/comparison.json').read_bytes()),
    failed_reproduction_invocations=['installed03_reproduction: collection exit4', 'installed03_reproduction02: one missing fixture collection error'],
    code_repairs='implemented_and_finite_verified', entry_survey='incomplete',
    native_legal_carry_witness='not_evaluated', single_box='not_evaluated', original3='not_evaluated',
    mixed_sequence='not_evaluated', capacity='not_evaluated',
    finite_endpoint_audit={key:residual[key] for key in ['unknown_count','prediction_sample_count',
        'whole_unknown_voxels_excluded_by_every_refined_endpoint','union_sample_predicted_visible']},
    finite_endpoint_audit_scope='23 refined endpoints of 27 at final selected seed; four unrefined are not proven unreachable; transit and other endpoints excluded from claim',
    deployment_authority='unavailable; user identified repository airport_container_real only',
    forbidden_changes_applied=False, independent_release_fabricated=False,
    safety_threshold_changes=False, unknown_cleared_without_evidence=False,
    remaining='Full-volume zero-unknown gate not met. Current finite outside-only views are insufficient in this run; global infeasibility is not established.')
(root/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')
print(json.dumps({key:summary[key] for key in ['task_execution','product_revision','entry_survey','single_box','original3']}))
