#!/usr/bin/env python3
"""Verify scoped delivery evidence and write its machine-readable decision."""
import hashlib
import json
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
from rclpy.serialization import deserialize_message
from moveit_msgs.srv import GetPositionIK

from luggage_gazebo import startup_joint_target, startup_observation
from luggage_gazebo.startup_joint_target import StartupViewJointModel
from luggage_planning.motion.offline_ik import JOINTS

ROOT = Path(__file__).resolve().parent
RUN = Path('docs/status/evidence/g11_connection_repair/20261121/claude_eval/coverage1')
PRODUCT = '04155d5f41af49b57bb6605da42eab7153d85530'


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def read(name):
    return json.loads((ROOT/name).read_text())


def main():
    tests = ET.parse(ROOT/'seed_installed_regression01.xml').getroot()
    suites = list(tests.iter('testsuite'))
    counts = {key: sum(int(s.attrib.get(key, 0)) for s in suites)
              for key in ('tests', 'failures', 'errors', 'skipped')}
    assert counts == dict(tests=111, failures=0, errors=0, skipped=0), counts
    build = read('production_build01/manifest.json')
    install = read('install_check01.json')
    assert build['revision'] == PRODUCT and build['passed'] and not build['concurrent_changes']
    assert install['passed'] and len(install['checks']) == 287
    imports = {}
    for module in (startup_observation, startup_joint_target):
        path = Path(module.__file__)
        source = Path('src/luggage_gazebo/luggage_gazebo')/path.name
        assert sha(path) == sha(source)
        committed = subprocess.check_output(['git', 'show', PRODUCT+':'+str(source)])
        assert hashlib.sha256(committed).hexdigest() == sha(source)
        imports[module.__name__] = dict(path=str(path), sha256=sha(path))

    native = read('native_guard_comparison02/manifest.json')
    assert native['controls_qualified'] and native['complete'] and len(native['calls']) == 4
    assert native['teardown'] == 'owned native child stopped'
    executable = Path('install-production/luggage_planning/lib/luggage_planning/snapshot_joint_path_node')
    assert sha(executable) == native['native_executable_sha256'], 'NATIVE_REUSE_IDENTITY_CHANGED'
    initial = read('seed_repair_initial_state.json')
    solver = 'src/luggage_planning/luggage_planning/motion/offline_ik.py'
    assert sha(solver) == initial['files'][solver]

    request = deserialize_message((RUN/'driver/0037_startup_view_ik_request.cdr').read_bytes(), GetPositionIK.Request).ik_request
    xml, semantic = (RUN/'runtime/robot.urdf').read_text(), (RUN/'runtime/robot.srdf').read_text()
    model = StartupViewJointModel(xml, semantic, native['model_sha256'])
    position, quaternion = request.pose_stamped.pose.position, request.pose_stamped.pose.orientation
    refined, detail = model.refine_seed(JOINTS, request.robot_state.joint_state,
        (position.x, position.y, position.z), (quaternion.x, quaternion.y, quaternion.z, quaternion.w))
    experiment = read('ik_visibility_comparison.json')
    witness = next(row for row in experiment['cells'] if row['case'] == 'request_seed')
    residual = float(np.max(np.abs(np.array(refined)-witness['joints'])))
    assert residual <= 1e-12
    detail['max_joint_difference_from_guarded_witness_rad'] = residual
    detail['native_reuse_identity_equal'] = True
    (ROOT/'implemented_seed_witness_equivalence.json').write_text(json.dumps(detail, indent=2)+'\n')

    cohorts = read('cohort_summary_recovered.json')
    prefix = read('unknown_segment_intersections.json')
    foreground = read('foreground_and_mask.json')
    robot = read('robot_visibility.json')
    static = read('static_foreground.json')
    witnesses = read('strict_historical_witnesses.json')
    assert prefix['unknown_voxels'] == 453 and prefix['intersected_voxels'] == dict(d555=0, livox=0)
    assert foreground['voxels_with_only_foreground_pixels'] == 371
    assert robot['robot_occluded_centers'] == 230
    assert static['measured_static_blocked_centers'] == 244
    assert static['measured_robot_or_static_blocked_centers'] == 443
    assert witnesses['all_eight_have_before_snapshot_witness']
    optical_geometry = [row for name, row in cohorts['geometry'].items() if name.startswith('d555/')]
    optical_receipts = [row for name, row in cohorts['receipts'].items() if name.startswith('d555/')]
    matched_zero = sum(row['free_zero_frames'] for row in optical_geometry)
    zero_crossing = sum(row['free_zero_but_hull_crossing_frames'] for row in optical_geometry)
    missing_zero = sum(row['free_zero_frames'] for row in optical_receipts) - matched_zero
    assert matched_zero == 607 and zero_crossing == 0 and missing_zero == 1
    assert all(row['accepted_count_mismatches'] == 0 for row in optical_geometry)
    failed = []
    for path in sorted((ROOT/'commands').glob('*/result.json')):
        row = json.loads(path.read_text())
        if row['exit'] != 0:
            failed.append(dict(name=row['name'], exit=row['exit'], record=str(path.relative_to(ROOT))))
    summary = dict(schema='observed_admission_followup_v1', product_revision=PRODUCT,
        engineering_scope='verified seed-hint optimization and bounded causal diagnosis; not complete packing repair',
        full_goal_complete=False,
        safety_policy_changes=False, runtime_extra_views=0, runtime_native_ik_calls_per_view=1,
        shared_ik_budget_s=10., installed_tests=counts, build_packages=len(build['packages']),
        build_concurrent_changes=build['concurrent_changes'], install_checks=len(install['checks']),
        installed_imports=imports, native_plan_only_calls=4, native_controls_qualified=True,
        native_reuse_identity_equal=True, implemented_hint_matches_guarded_witness=True,
        map_acquisitions=0, admission_calls=0, scored_cases=0, live_cases=0,
        physical_motions=0, simulator_processes=0,
        retained_pre_snapshot_clouds=prefix['retained_pre_snapshot_clouds'], optical_zero_matched_clouds=matched_zero,
        optical_zero_matched_clouds_crossing_hull=zero_crossing, optical_zero_unmatched_receipts=missing_zero,
        retained_prefix_unknown_intersections=prefix['intersected_voxels'], unknown_voxels=453,
        measured_foreground_voxels_one_frame=foreground['voxels_with_only_foreground_pixels'],
        own_robot_occluded_centers_measured=robot['robot_occluded_centers'],
        own_robot_occluded_centers_refined_historical=experiment['cells'][0]['robot_occluded_centers'],
        own_robot_occluded_centers_alternative=witness['robot_occluded_centers'],
        static_pedestal_occluded_centers=static['measured_static_blocked_centers'],
        own_robot_or_static_occluded_centers_measured=static['measured_robot_or_static_blocked_centers'],
        strict_before_preserved_floor_compatible_hits=witnesses['preserved_witnesses'],
        failures_preserved=failed,
        unresolved=['independently qualified physical floor/bump/calibration source',
                    'camera viewpoint avoiding measured static foreground within existing action budget',
                    'actual observed-map gain after a different physical robot branch',
                    'complete single-box/original3 and connection live coverage',
                    'mixed-sequence capacity and complete cycle timing'],
        evidence_limits=['finite model visibility is not measured free space or native ray integration',
                         'one compatible endpoint does not prove unique historical writer/material',
                         'unretained historical frames and one unmatched optical zero receipt remain unknown',
                         'current connector is not historical MoveGroup reproduction',
                         'generation1 acquisition cap deviation and aggregate accounting gaps retained',
                         'command RSS is per-child maximum; combined concurrent RSS was not measured'])
    (ROOT/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')
    print(json.dumps({key: summary[key] for key in ('product_revision', 'full_goal_complete', 'installed_tests',
        'build_packages', 'install_checks', 'native_plan_only_calls', 'native_reuse_identity_equal')}))


if __name__ == '__main__':
    main()
