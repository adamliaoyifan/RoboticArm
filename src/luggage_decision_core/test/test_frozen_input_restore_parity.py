"""Selected input restoration preserves the original replay owner's outputs."""
from dataclasses import fields
import gzip
import importlib
import json
from pathlib import Path
import numpy as np
import pytest
from rclpy.serialization import deserialize_message
from luggage_msgs.msg import SurfaceContractV2
from luggage_msgs.srv import PrepareJointOperationV2
from moveit_msgs.msg import PlanningScene
from luggage_decision_tools.inputs import read_matrix
from luggage_decision_tools.frozen_inputs import restore_single
from luggage_decision_tools.evidence import EvidenceStore

ROOT = Path(__file__).resolve().parents[3]
RESTORE=Path('/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_line1_diag_self_collision/20261211')


@pytest.mark.parametrize('unit',['inputs03_seed0','A2_seed0','B2_seed0'])
def test_selected_inputs_match_original_decoder_arrays_and_identity(tmp_path,unit):
    matrix=read_matrix(ROOT/'docs/plans/PLANNING_CPP_JOINT_DECISION_MVP_INPUTS_20261211.json')
    current=restore_single(matrix,unit,replay_tools=ROOT/'scripts/production',restore_tools=RESTORE)
    archived=current['source'];folder=archived.parent.parent/'frozen_inputs/inputs03'
    report=json.loads((folder/'manifest.json').read_text())
    if unit.startswith('inputs03'):
        reference=importlib.import_module('preparation_replay_fixture').build_fixture(folder,report,0)
    else:
        reference=importlib.import_module('restore_fixture').restore(folder,report,0,source=archived)
    # assemble_snapshot creates a new typed CDR buffer on each restoration.
    # Its alignment padding is unspecified; preserve both original buffers,
    # while comparing all source/volume and surface-content fields exactly.
    surfaces=[]
    for name,fixture in [('current',current),('reference',reference)]:
        surface=fixture['snapshot'].surface;surfaces.append(surface)
        store=EvidenceStore(tmp_path/name)
        store.cdr('surface.cdr',surface.surface_cdr)
        store.blob('surface.record.json',surface.record_json)
        store.blob('surface.confirmation.json',surface.confirmation_json)
        store.finish(dict(identity=surface.identity))
    assert current['snapshot'].source==reference['snapshot'].source
    assert current['snapshot'].volume==reference['snapshot'].volume
    assert surfaces[0].record_json==surfaces[1].record_json
    assert surfaces[0].confirmation_json==surfaces[1].confirmation_json
    assert surfaces[0].identity==surfaces[1].identity
    assert (deserialize_message(surfaces[0].surface_cdr,SurfaceContractV2)==
            deserialize_message(surfaces[1].surface_cdr,SurfaceContractV2))
    assert current['launch']==reference['launch'] and current['case']==reference['case']
    assert current['original_binding']==reference['original_binding']
    expected,actual=reference['context'],current['context']
    assert actual.domain==expected.domain
    for name in ('domain_sha256','policy_sha256','samples_sha256'):
        assert getattr(actual,name)==getattr(expected,name)
    assert actual._model.as_dict()==expected._model.as_dict()
    for field in fields(actual._height_map):
        a,b=getattr(actual._height_map,field.name),getattr(expected._height_map,field.name)
        if isinstance(a,np.ndarray):
            assert a.dtype==b.dtype and a.shape==b.shape
            assert np.array_equal(a,b,equal_nan=True),field.name
        else:assert a==b,field.name
    raw_request=gzip.decompress((archived/'prepare_request.cdr.gz').read_bytes())
    raw_scene=gzip.decompress((archived/'derived_scene.cdr.gz').read_bytes())
    assert current['raw_request']==raw_request and current['raw_scene']==raw_scene
    assert current['request']==deserialize_message(raw_request,PrepareJointOperationV2.Request)
    assert current['baseline']==deserialize_message(raw_scene,PlanningScene)
    (tmp_path/'parity.json').write_text(json.dumps(dict(unit=unit,observed_snapshot=True,
        domain_policy_samples=True,derived_request_scene=True)))
