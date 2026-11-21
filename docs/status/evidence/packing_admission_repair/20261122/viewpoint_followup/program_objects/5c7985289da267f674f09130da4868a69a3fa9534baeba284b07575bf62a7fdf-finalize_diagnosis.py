#!/usr/bin/env python3
"""Read-only matrix assertions plus an explicitly scoped decision record."""
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent


def main():
    raw = (ROOT/'camera_origins.json').read_bytes()
    matrix = json.loads(raw)
    freeze = json.loads((ROOT/'matrix_freeze.json').read_text())
    assert hashlib.sha256(raw).hexdigest() == freeze['sha256']
    assert matrix['complete'] and len(matrix['cells']) == 5
    assert len(matrix['floor_keys']) == len({tuple(key) for key in matrix['floor_keys']}) == 240
    assert matrix['baseline_position_error_m'] <= 1e-9 and matrix['baseline_rotation_error_rad'] <= 1e-9
    baseline = matrix['cells'][0]
    assert baseline['case'] == 'baseline' and baseline['joints'] is not None
    converged = [row for row in matrix['cells'] if row['joints'] is not None]
    assert len(converged) == 3
    assert all(row['predicted_visible_floor'] <= baseline['predicted_visible_floor'] for row in converged)
    for row in converged:
        assert sum(row['floor_visibility_mask']) == row['predicted_visible_floor']
        assert sum(row['witness_visibility_mask']) == row['predicted_visible_witness']
        assert row['refinement']['fk_position_residual_m'] <= 1e-6
        assert row['refinement']['fk_rotation_residual_rad'] <= 1e-6
    outcome = dict(schema='full_aperture_origin_decision_v1', matrix_complete=True,
        domain_intents=len(matrix['cells']), pure_ik_refinements=len(matrix['cells']),
        floor_samples=len(matrix['floor_keys']), improvement_witness='not_found_in_tested_domain',
        native_plan_calls=0, native_call_allowance=freeze['maximum_native_calls'],
        native_skip_reason='no candidate improved the baseline metric; no new route certificate claimed',
        runtime_changes=False, map_acquisitions=0, admission_calls=0, actions=0, scored_cases=0,
        full_goal_complete=False, frozen_matrix=freeze)
    (ROOT/'summary.json').write_text(json.dumps(outcome,indent=2)+'\n')
    print(json.dumps(outcome))


if __name__ == '__main__':
    main()
