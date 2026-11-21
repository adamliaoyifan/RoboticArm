#!/usr/bin/env python3
"""Read current bytes against completed engineering; do not execute new cases."""
import hashlib
import json
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parent


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    original = json.loads((ROOT/'engineering/summary.json').read_text())
    unchanged = {}
    # Later work changed only startup observation and its install coverage. Do
    # not treat unrelated README/skill/installation-list changes as core parity.
    for name, expected in original['optimized_files'].items():
        if name.startswith(('src/luggage_packing/', 'src/luggage_planning/luggage_planning/',
                            'src/luggage_planning/test/', 'src/uld_occ_observer/')) and not name.endswith('README.md'):
            path = Path(name)
            actual = sha(path)
            assert actual == expected, name
            unchanged[name] = dict(expected_sha256=expected, actual_sha256=actual)
    assert len(unchanged) >= 10
    latest = json.loads((ROOT/'view_input_boundary/summary.json').read_text())
    assert latest['passed'] and latest['distinct_tests'] == 174
    install = json.loads((ROOT/'view_input_boundary/install_check.json').read_text())
    build = json.loads((ROOT/'view_input_boundary/build/manifest.json').read_text())
    assert install['passed'] and build['passed'] and not build['concurrent_changes']
    modules = {}
    for name, record in latest['modules'].items():
        source = Path('src/luggage_gazebo/luggage_gazebo')/(name+'.py')
        installed = Path(record['path'])
        assert sha(source) == sha(installed) == record['sha256']
        modules[name] = record
    preserved = {}
    for name in ('engineering', 'observation_followup', 'viewpoint_followup', 'partial_view_followup',
                 'coupled_view_followup', 'preview_map_followup', 'balanced_view_followup',
                 'view_intent_implementation', 'view_input_boundary'):
        directory = ROOT/name
        # The actual read-only seal verifier was already run; here retain the
        # exact identity of that proof and of its immutable manifest.
        preserved[name] = dict(manifest_sha256=sha(directory/'manifest.sha256'),
            summary_sha256=sha(directory/'summary.json'), report_sha256=sha(directory/'REPORT.md'))
    result = dict(audit_revision=subprocess.check_output(['git', 'rev-parse', 'HEAD'], text=True).strip(),
        audit_kind='current source/install identity and requirement assessment; no new experiment',
        unchanged_admission_core=unchanged, current_startup_modules=modules, sealed_evidence=preserved,
        requirements=[
            dict(id='1-mechanism', status='demonstrated_scoped',
                 observation='voxel-top quantization and independent release-unknown refusal coexist; reproducible producer/consumer controls'),
            dict(id='1-physical-source', status='unknown',
                 missing='independent floor/empty-scene/uncertainty and unique historical server-side update provenance'),
            dict(id='2-necessary-optimization', status='implemented_offline_verified',
                 observation='snapshot-owned support reuse; measured-state IK hint; bounded aperture/dual-sensor intent; corrupt-input refusal'),
            dict(id='2-real-robot-feasibility', status='interface_and_geometry_supported_not_field_qualified',
                 observation='measured map, own URDF, calibrated active scene, explicit context, native guard and shared deadline; actual benefit unmeasured'),
            dict(id='documentation-and-prevention', status='delivered',
                 observation='reports, exact programs, failures, resource deviations, nearby contracts/tests and project skill'),
            dict(id='resource-contract', status='not_met',
                 observation='original native acquisition allowance exceeded; early aggregate admission/worker counts not fully established; disclosed without retroactive authorization'),
            dict(id='live-acceptance-and-capacity', status='not_evaluated_current_engineering',
                 observation='outside current no-live plan; original historical verdicts preserved')],
        full_goal_complete=False, new_native_calls=0, new_admission_calls=0, new_sensor_acquisitions=0,
        new_live_cases=0, safety_policy_changes=0,
        original_deadline='2026-11-22T07:55:05+08:00')
    (ROOT/'GOAL_REQUIREMENTS_AUDIT.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(dict(unchanged_core_files=len(unchanged), installed_modules=len(modules),
        sealed_evidence=len(preserved), full_goal_complete=False)))


if __name__ == '__main__':
    main()
