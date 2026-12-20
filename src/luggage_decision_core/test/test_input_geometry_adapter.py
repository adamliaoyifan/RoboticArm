"""Frozen measured rasters and contact quality feed the installed C++ boundary."""
import json
import time
from pathlib import Path
import pytest
from ament_index_python.packages import get_package_prefix
from luggage_decision_tools.inputs import read_matrix
from luggage_decision_tools.frozen_inputs import restore_single
from luggage_decision_tools.input_geometry import geometry_dto,box_dto,rectangles
from luggage_decision_tools.core_client import CoreClient

ROOT = Path(__file__).resolve().parents[3]
RESTORE=Path('/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_line1_diag_self_collision/20261211')


@pytest.mark.parametrize('source', ['manifest', 'flat', 'operation', 'legacy', 'absent'])
def test_geometry_replays_recorded_support_without_environment(monkeypatch, source):
    from luggage_decision_tools import input_geometry
    from luggage_packing.continuous_support import CONTINUOUS, NATIVE, support_settings

    monkeypatch.setenv('ELFIN_SUPPORT_POLICY', 'invalid')
    monkeypatch.setattr('luggage_description.scene_tf_config_utils.load_scene_tf_config', lambda path: {})
    monkeypatch.setattr(input_geometry, 'observed_geometry', lambda *args, **kwargs: kwargs)
    resolved = dict(scene_tf_config='scene.yaml')
    launch = dict(resolved=resolved)
    thresholds = dict(max_plane_rms_m=.002)
    if source == 'manifest':
        thresholds = support_settings(CONTINUOUS, thresholds)['support_thresholds']
        launch['support_policy'] = dict(policy=CONTINUOUS, thresholds=thresholds)
        resolved['operation_support_policy'] = NATIVE
    elif source == 'flat':
        launch.update(support_policy=CONTINUOUS, support_thresholds=thresholds)
    elif source == 'operation':
        resolved.update(operation_support_policy=CONTINUOUS,
                        operation_support_thresholds_json=json.dumps(thresholds))
    elif source == 'legacy':
        resolved.update(support_policy=CONTINUOUS, support_thresholds=thresholds)
    params = geometry_dto(dict(launch=launch, snapshot=None, raw_scene=b''))
    assert params['support_policy'] == (NATIVE if source == 'absent' else CONTINUOUS)
    assert params['support_thresholds'] == (None if source == 'absent' else thresholds)


def test_exact_raster_encoding_retains_unknown_and_separate_levels():
    source=[[.53,.53,None],[.53,.53,.73],[.73,None,.73]]
    reconstructed=[[None]*3 for _ in range(3)]
    for x0,x1,y0,y1,value in rectangles(source):
        for x in range(x0,x1):
            for y in range(y0,y1):reconstructed[x][y]=value
    assert reconstructed==source


def test_eval_placement_inset_is_finite_nonnegative():
    from luggage_decision_tools.input_geometry import checked_inset
    assert checked_inset(0)==0. and checked_inset('0.05')==.05 and checked_inset(.03)==.03
    for bad in (-.01,float('nan'),float('inf')):
        with pytest.raises(ValueError,match='INVALID_EVAL_PLACEMENT_INSET'):
            checked_inset(bad)


@pytest.mark.parametrize('unit',['inputs03_seed0','A2_seed0','B2_seed0'])
def test_frozen_arrays_to_cpp_value_input(tmp_path,unit):
    matrix=read_matrix(ROOT/'docs/plans/PLANNING_CPP_JOINT_DECISION_MVP_INPUTS_20261211.json')
    fixture=restore_single(matrix,unit,replay_tools=ROOT/'scripts/production',restore_tools=RESTORE)
    geometry,opening=geometry_dto(fixture)
    assert geometry['hull']['lower'][2]==.53 and geometry['hull']['upper'][2]==2.01
    assert geometry['supports']
    prefix=Path(get_package_prefix('luggage_decision_core')).parent
    with CoreClient(prefix,tmp_path/'core') as core:
        began=time.monotonic();item,receipts=box_dto(fixture,core,deadline=began+10.)
        assert item['contacts'],[(r['reason'],r['query_uv']) for r in receipts]
        request=dict(operation='placements',scene=geometry,box=item)
        result=core.call(request)
    (tmp_path/'input_geometry.json').write_text(json.dumps(dict(request=request,opening=opening,quality_receipts=receipts,
                                                             result=result),indent=2))
    assert result['status']!='INPUT_INVALID',result
    assert result['placements'],result
    assert all(p['support_ratio'] >= geometry['min_support_ratio']-1e-9 for p in result['placements'])
    # The new selector may conservatively omit placements, but every emitted
    # frozen-input binding must satisfy the unchanged P0-A geometry/support gate.
    from luggage_planning.joint_operation.placement_admission import BoundPlacementAdmission
    from luggage_planning.placement_prior.contracts import Transform
    from luggage_planning.planning_contract.attachment_geometry import freeze_geometry
    from luggage_planning.attachment.attachment_geometry_policy import load_attachment_geometry_policy
    def typed(p):return Transform(tuple(p['translation']),tuple(p['quaternion_xyzw']))
    admission=BoundPlacementAdmission(fixture['snapshot'].surface,fixture['snapshot'].volume,
                                     typed(geometry['world_from_container']),release_gap_m=.05)
    limits=load_attachment_geometry_policy(fixture['launch']['resolved'].get('attachment_geometry_config',''))
    parity=[]
    for placement in result['placements']:
        for binding in placement['bindings']:
            inverse=typed(binding['box_from_tool']).inverse()
            envelope=freeze_geometry(item['dimensions_wdh'],inverse.translation,inverse.quaternion_xyzw,limits)
            verdict=admission.check(envelope,typed(placement['container_from_box']))
            assert verdict['min_support_ratio'] == geometry['min_support_ratio']
            assert verdict['support_ratio'] == pytest.approx(placement['support_ratio'], abs=1e-9)
            parity.append(dict(accepted=verdict['accepted'],reason=verdict.get('reason')))
    (tmp_path/'frozen_admission_parity.json').write_text(json.dumps(parity,indent=2))
    assert parity and all(row['accepted'] for row in parity),parity
