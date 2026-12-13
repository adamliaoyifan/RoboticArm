"""Summarize Step 0 evidence without promoting partial gates to acceptance."""
import argparse
import hashlib
import json
import statistics
from pathlib import Path


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('evidence',type=Path);a=p.parse_args();root=a.evidence
    read=lambda name:json.loads((root/name).read_text())
    native=read('native_breakdown.json');fixed=read('fixed_witness02/result.json');ik=read('ikfast_audit.json');atlas=read('atlas_identity_probe.json')
    b=[native['units'][f'seed{i}_B'] for i in range(3)]
    ceilings=[u['local_only_gross_ceiling_s'] for u in b]
    summary=dict(status='blocked',step2_started=False,execution_authorized=False,
        plan_revision='4dcc492b7d9a8773b59a3fe4d5215d3e28b899e3',
        wp01=dict(status='partial',fixed_witnesses=len(fixed['cases']),native_rechecks=sum(len(v['responses']) for v in fixed['variants'].values()),fixed_witness_difference_count=fixed['fixed_witness_difference_count'],certificate_arithmetic=native['certificate_arithmetic'],
            baseline_recommendation='0bb39929 remains a research candidate only; no qualified A1 baseline frozen. No evidence here justifies relabelling missing certificates as equivalent deduplication.'),
        wp02=dict(status='partial',outer_timeline_closure_max_error_s=max(abs(v['closure_error_s']) for v in native['units'].values()),
            T_ceiling_s=None,T_ceiling_status='not_evaluated: qualified A1 matrix absent and causal connection/candidate eliminability unproved',
            historical_B_place_only_gross_ceiling_s=ceilings,historical_B_place_only_gross_ceiling_median_s=statistics.median(ceilings),
            historical_B_all_local_ik_gross_ceiling_s=[u['all_local_and_ik_gross_ceiling_s'] for u in b],
            historical_B_required_35pct_s=statistics.median(u['wall_s'] for u in b)*.35,
            rule='PLACE whole stage zero-cost is an optimistic bound, not a prediction; required current-scene revalidation and query/refinement remain. All-local includes PICK outside Step 2 V1 scope.',
            instrumentation_gaps=b[0]['instrumentation_gaps']),
        wp03=dict(status='partial',strict_loader=atlas['attempts'],matrix='not_run: stop after Step 0 model qualification failure; no A1 baseline'),
        wp04=dict(status=ik['status'],groups=ik['groups'],fallback='Current-model native continuous/multi-seed IK is the planned alternative; not implemented or qualified in this task.'),
        blockers=['Historical IKFast cannot be consumed as a qualified unchanged solver under the frozen 10 micrometre mathematical gate.',
            'Qualified Atlas A0/A1 three-seed matrix is absent.',
            'Fine local attribution and causal extended T_ceiling are not established by the archived fields.'],
        step2_acceptance={name:'not_evaluated' for name in ['selected_certificate_3_of_3','layout_nonregression','positive_coverage_100pct','certificate_count_or_exact_dedup','focused_and_six_new_controls','witness_hit_70pct_min10','zero_redundant_place_resolve','online_ik_minus50pct','frontier_compact_minus40pct','failed_connections_minus30pct_min10','wall_minus35pct_and_half_ceiling','index_256MiB_and_RSS_plus150MiB_and_request_2GiB','nominal_duration_worse_no_more15pct']})
    (root/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    (root/'atlas_a0_a1_matrix.json').write_text(json.dumps(dict(status='not_run',reason='Step 0 blocker reported before starting paired experiments',units=[dict(seed=s,variant=v,status='not_run',wall_s=None,certified=None) for s in range(3) for v in ('A0','A1')],execution_authorized=False),indent=2)+'\n')
    print(json.dumps(dict(status=summary['status'],historical_local_median_s=statistics.median(ceilings),T_ceiling_s=None)))

if __name__=='__main__':main()
