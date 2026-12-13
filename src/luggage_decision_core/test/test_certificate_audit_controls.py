"""M9/M10 official installed audit CLI consumes real pinned-native CDR receipts."""
import copy
import json
import os
from pathlib import Path
import subprocess
import pytest
from ament_index_python.packages import get_package_prefix
from rclpy.serialization import deserialize_message,serialize_message
from luggage_msgs.srv import ValidateRouteV2
from luggage_decision_tools.evidence import EvidenceStore,read_cdr,sha256
from luggage_decision_tools.evidence import atomic_json

ROOT = Path(__file__).resolve().parents[3]
BASELINE=Path('/tmp/elfin-planning-demand-v2/install-p0a-closed')
DEFAULT_SOURCE=Path('/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261211/attempt01/wp_m2/motion06/motion/box01')


def derive(tmp_path,mutation):
    source=Path(os.environ.get('MVP_CERTIFICATE_FIXTURE',str(DEFAULT_SOURCE)))
    manifest=json.loads((source/'manifest.json').read_text());record=copy.deepcopy(manifest['result'])
    sent=read_cdr(source,manifest['payload_inventory']['request.cdr'])
    received=read_cdr(source,manifest['payload_inventory']['response.cdr'])
    request=deserialize_message(sent,ValidateRouteV2.Request)
    response=deserialize_message(received,ValidateRouteV2.Response)
    if mutation=='missing_samples':request.legs[2].n_samples=0;sent=serialize_message(request)
    if mutation=='scene_changed':request.load_state_scenes[1].name+='-changed';sent=serialize_message(request)
    if mutation=='trajectory_changed':request.legs[3].sample_positions_flat[7]+=.01;sent=serialize_message(request)
    if mutation=='fake_success':response.all_valid=False;received=serialize_message(response)
    if mutation=='wrong_identity':response.model_sha256='0'*64;received=serialize_message(response)
    if mutation=='bad_interpolation':
        request.legs[3].sample_positions_flat[7]+=.01;sent=serialize_message(request)
        record['certificate_id']=sha256(sent+received)
    for name,key,value in [('deadline','elapsed_s',10.01),('tilt','tilt_upper_deg',10.1),
                           ('collision','raw_tool_arm_minimum_m',-.0001),('duplicate_box','unique_box',False),
                           ('old_cargo_changed','previous_cargo_unchanged',False)]:
        if mutation==name:record['observation'][key]=value
    if mutation=='wrong_model_file':record['model_resources']['urdf_sha256']='0'*64
    if mutation=='wrong_selected_endpoint':record['selected']['placement']['container_from_box']['translation'][0]+=.1
    if mutation=='wrong_grasp_offset':record['selected']['pick_contact_offset_box_m'][0]+=.1
    store=EvidenceStore(tmp_path/'unit');store.cdr('request.cdr',sent);store.cdr('response.cdr',received)
    store.finish(record)
    completion=json.loads((source/'completion.json').read_text())
    raw_manifest=(store.root/'manifest.json').read_bytes()
    completion.update(manifest_sha256=sha256(raw_manifest),response_bytes=len(raw_manifest))
    atomic_json(store.root/'completion.json',completion)
    if mutation=='missing_raw':(store.root/store.inventory['request.cdr']['file']).unlink()
    if mutation=='wrong_sha':
        path=store.root/store.inventory['request.cdr']['file'];data=bytearray(path.read_bytes());data[-1]^=1;path.write_bytes(data)
    return store.root


@pytest.mark.parametrize('mutation', ['healthy','missing_raw','wrong_sha','missing_samples','scene_changed',
    'trajectory_changed','fake_success','wrong_identity','bad_interpolation','deadline','tilt','collision',
    'duplicate_box','old_cargo_changed','wrong_model_file','wrong_selected_endpoint','wrong_grasp_offset'])
def test_m9_m10_actual_cdr_audit_cli(tmp_path,mutation):
    unit=derive(tmp_path,mutation);prefix=Path(get_package_prefix('luggage_decision_core'))
    command=[str(prefix/'lib/luggage_decision_core/cpp_joint_shadow'),'--matrix',str(ROOT/'docs/plans/PLANNING_CPP_JOINT_DECISION_MVP_INPUTS_20261211.json'),
        '--phase','audit','--unit',str(unit),'--evidence',str(tmp_path/'audit'),
        '--baseline-prefix',str(BASELINE),'--candidate-prefix',str(prefix.parent),'--domain','224','--cpus','10','11']
    child=subprocess.run(command,capture_output=True,text=True,timeout=60.)
    (tmp_path/'cli.log').write_text(child.stdout+child.stderr)
    result=json.loads((tmp_path/'audit/result.json').read_text())
    if mutation=='healthy':
        assert child.returncode==0 and result['verdict']=='PASS',result
        assert result['independent_tilt'] and result['independent_raw_distance'] and result['controller_samples_verified']
    else:
        assert child.returncode!=0 and result['verdict']=='BLOCKED',result
