"""Synthetic completion identity, rotated geometry and clock-union controls."""
import copy
import json
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

import campaign_report as report
from luggage_description.container_geometry import ContainerGeometry
from luggage_planning.placement_prior.contracts import Transform


@pytest.fixture
def evidence():
    return report.Evidence(report.REPOSITORY)


def plan(digest='completed', position=(0., 0., .63), dimensions=(.4, .2, .2)):
    return dict(plan_digest=digest, candidate_id='candidate-'+digest, request_id='request-'+digest,
        dimensions=list(dimensions), world_from_settled_box=dict(
            translation=list(position), quaternion_xyzw=[0., 0., 0., 1.]), source=digest+'.cdr')


def test_unexecuted_admissions_and_prepared_plans_do_not_count():
    candidate = plan('unexecuted')
    assert report.bind_completed([], [candidate], [candidate]) == []
    with pytest.raises(ValueError, match='WITHOUT_PREPARE_AND_EXECUTE'):
        report.bind_completed([dict(index=1, plan_digest='unexecuted')], [candidate], [])


def test_execute_pose_authority_requires_prepare_agreement_and_unique_completion():
    prepared = plan()
    check = dict(prepared, source='execute_check.gz')
    done = [dict(index=1, plan_digest='completed', success=True)]
    rows = report.bind_completed(done, [prepared], [check, check, plan('unexecuted')])
    assert len(rows) == 1 and rows[0]['execution_checks'] == ['execute_check.gz']*2
    changed = copy.deepcopy(check)
    changed['world_from_settled_box']['translation'][0] += .1
    with pytest.raises(ValueError, match='TARGET_MISMATCH'):
        report.bind_completed(done, [prepared], [check, changed])
    with pytest.raises(ValueError, match='IDENTITY_INVALID'):
        report.bind_completed(done+done, [prepared], [check])


def test_world_container_translation_rotation_and_rotated_footprint(evidence):
    world_from_container = Transform((4., -3., 1.), tuple(Rotation.from_euler('z', 90, degrees=True).as_quat()))
    local = Transform((.1, -.2, .63), tuple(Rotation.from_euler('z', 90, degrees=True).as_quat()))
    world = world_from_container.compose(local)
    box = dict(plan(), index=1, world_from_settled_box=dict(
        translation=list(world.translation), quaternion_xyzw=list(world.quaternion_xyzw)))
    geometry = ContainerGeometry(1, 'container_link', 2., 2., .53, 2.01)
    result = report.commanded_layout([box], geometry, world_from_container.inverse(), evidence)
    actual = result['boxes'][0]['planned_pose_container']
    assert np.allclose(actual['translation'], local.translation)
    corners = evidence.geometry.corners(actual, box['dimensions'])
    assert np.allclose(np.ptp(corners, axis=0), (.2, .4, .2))
    assert result['metrics']['floor_boxes'] == 1
    assert result['metrics']['nominal_floor_utilization'] == pytest.approx(.08/4)


@pytest.mark.parametrize('offset,gap,area', ((.6, .2, .16), (.4, 0., .16), (.2, 0., .12)))
def test_nominal_gaps_and_union_do_not_double_count_overlap(evidence, offset, gap, area):
    boxes = [dict(plan('one', (-.3, 0., .63)), index=1),
             dict(plan('two', (-.3+offset, 0., .63)), index=2)]
    result = report.commanded_layout(boxes, ContainerGeometry(1, 'container_link', 2., 2., .53, 2.01),
                                     Transform((0., 0., 0.), (0., 0., 0., 1.)), evidence)
    assert result['pairs'][0]['planned_nominal_xy_gap_m'] == pytest.approx(gap)
    assert result['metrics']['nominal_grounded_footprint_union_m2'] == pytest.approx(area)


def test_timing_union_and_clock_domains_stay_separate(evidence):
    def boundary(kind, start, end):
        return dict(kind=kind, start_monotonic_ns=int(start*1e9),
                    end_monotonic_ns=int(end*1e9), reason='CONTROL')
    native = [boundary('local', 1., 5.), boundary('local', 2., 4.), boundary('connection', 4., 7.)]
    box = dict(index=1, begin=0., end=20., status='complete', placed=True, plan_digest='done',
        cycle_host_s=20., prepare_host_s=8., stages={'prepare':[8.], 'execute':[10.], 'return_pick_ready':[2.]},
        preparations=[dict(request_id='r', start_host_s=0., end_host_s=8.,
            search=dict(first_solution_s=3., improvement_s=5.))], execution_directories=['exec'],
        measurement_status='complete')
    execution = dict(directory='exec', stages=[dict(stage='observe',start_host_ns=int(8e9),
        end_host_ns=int(18e9),host_s=10.,ros_s=20.)],settling=[],
        events=[dict(file='stage',host_ns=int(8e9),value=dict(ros_stamp_ns=int(100e9)))])
    timing = dict(box_ledger=dict(boxes=[box]), native_boundaries=native, execution=[execution],
        driver_stages=[dict(stage='observe',begin=10.,elapsed_s=3.),
                       dict(stage='return_pick_ready',begin=18.,elapsed_s=2.)])
    row = report.timing_boxes(timing, evidence.records.interval_union)[0]
    assert row['native']['host_union_s'] == 6.
    assert row['native']['kinds']['local']['host_union_s'] == 4.
    assert row['observation']['host_union_s'] == 10.  # Nested driver observation adds no time.
    assert row['execution']['host_union_s'] == 10.
    assert row['execution']['sim_union_s'] == 20.
    assert row['return_to_ready']['host_union_s'] == 2.
    assert row['cycle_host_s'] == 20.  # Never add the 6 s native child to the parent.
    assert row['preparations'][0]['search']['first_solution_s'] == 3.


def test_missing_case_stays_not_evaluated(tmp_path, evidence):
    assert report.analyze_case(dict(id='seed1', evidence=str(tmp_path/'absent')), {}, evidence) == {
        'case':'seed1', 'status':'not_evaluated'}


def test_unstarted_campaign_does_not_claim_zero_boxes_or_target_pass(tmp_path):
    bundle = tmp_path/'bundle.json'
    bundle.write_text(json.dumps(dict(workspace=str(report.REPOSITORY), cases=[
        dict(id=name, evidence=str(tmp_path/name)) for name in report.BASELINE_COUNTS])))
    result = report.report(bundle)
    assert len(result['cases']) == 5
    assert all(row['status'] == 'not_evaluated' and 'completed_boxes' not in row
               and 'target_met' not in row for row in result['cases'])
    assert result['physical_maximum'] == result['success_rate'] == 'not_evaluated'


def test_open_native_boundary_is_not_reported_as_complete(evidence):
    row = dict(kind='local',start_monotonic_ns=int(1e9),end_monotonic_ns=None,reason='unfinished')
    result = report.native_unions([row],0.,2.,evidence.records.interval_union)
    assert result['status'] == 'partial' and result['calls'] == 1 and result['timed_calls'] == 0
