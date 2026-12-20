"""Installed C++ client controls at both real RMW byte boundaries."""
from contextlib import contextmanager
import copy
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import pytest
from ament_index_python.packages import get_package_prefix
from rclpy.serialization import deserialize_message,serialize_message
from luggage_msgs.srv import ValidateRouteV2
from luggage_decision_tools.decision_rehearsal import direct_core,preserve_certificate
from luggage_decision_tools.evidence import CapturedLog,EvidenceStore,read_cdr,sha256
from luggage_decision_tools.native_runtime import NativeCertificateRuntime

BASE=Path('/tmp/elfin-planning-demand-v2/install-p0a-closed')
SOURCE=Path('/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261211/attempt01/wp_m2/motion06/motion/box01')
MODEL=Path('/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_p0a_self_collision_repair/20261211/gen2/g2r/inputs03_seed0/self_collision')


def prefix():return Path(get_package_prefix('luggage_decision_core')).parent


def query(core,root,request,*,remaining=10.):
    raw=serialize_message(request);path=root/'draft.cdr';path.write_bytes(raw)
    return core.call(dict(operation='certify_route',request_path=str(path),request_sha256=sha256(raw),
        request_start_steady_s=time.monotonic()-(10.-remaining),capture_folder=str(root/'wire')))['certificate']


@contextmanager
def peer(root,mode):
    root.mkdir();log=CapturedLog(root/'peer.log')
    model=sha256((MODEL/'model.urdf').read_bytes()+(MODEL/'model.srdf').read_bytes())
    child=subprocess.Popen([str(prefix()/'luggage_decision_core/lib/luggage_decision_core/decision_certification_peer'),
                            str(root),model,mode],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    try:
        until=time.monotonic()+10.
        while not (root/'ready').exists() and time.monotonic()<until:
            assert child.poll() is None,(root/'peer.log').read_text()
            time.sleep(.01)
        assert (root/'ready').exists()
        yield root
    finally:
        if child.poll() is None:os.killpg(child.pid,signal.SIGKILL)
        child.wait(timeout=2.);log.close()
        (root/'teardown.json').write_text(json.dumps(dict(all_exited=child.poll() is not None)))


def client(root):return direct_core(prefix(),root/'core',urdf=MODEL/'model.urdf',srdf=MODEL/'model.srdf')


def peer_request(request_id):
    # The timed CLI validates all six axis limits before contacting the peer.
    return ValidateRouteV2.Request(request_id=request_id, scene_digest='scene', route_digest='route',
                                   joint_velocity_limits=[.3]*6, joint_acceleration_limits=[.5]*6)


def test_cpp_rmw_capture_retains_actual_peer_padding_and_rejects_corruption(tmp_path):
    request=peer_request('padding')
    with peer(tmp_path/'peer','normal') as remote,client(tmp_path) as core:
        result=query(core,tmp_path,request)
        assert result['accepted'] and result['capture_complete'] and result['workers_active']==0,result
        until=time.monotonic()+1.
        while not (remote/'response1.cdr').exists() and time.monotonic()<until:time.sleep(.005)
        sent=Path(result['request_path']).read_bytes();received=Path(result['response_path']).read_bytes()
        assert sent==(remote/'request1.cdr').read_bytes()
        assert received==(remote/'response1.cdr').read_bytes()
        response=deserialize_message(received,ValidateRouteV2.Response)
        assert serialize_message(response)!=received,'Nonzero peer padding must survive the client capture'
        store=EvidenceStore(tmp_path/'stored')
        assert preserve_certificate(result,tmp_path/'wire',store)==sha256(sent+received)
        assert read_cdr(store.root,store.inventory['response.cdr'])==received
        incomplete=copy.deepcopy(result);incomplete['capture_complete']=False
        with pytest.raises(ValueError,match='CAPTURE_INCOMPLETE'):
            preserve_certificate(incomplete,tmp_path/'wire',EvidenceStore(tmp_path/'missing'))
        corrupted=bytearray(received);corrupted[-1]^=1;Path(result['response_path']).write_bytes(corrupted)
        with pytest.raises(ValueError,match='HASH_MISMATCH'):
            preserve_certificate(result,tmp_path/'wire',EvidenceStore(tmp_path/'corrupted'))
        (tmp_path/'result.json').write_text(json.dumps(result,indent=2))


@pytest.mark.parametrize('mode',['hang','late','wrong_model'])
def test_cpp_timeout_late_reply_and_model_identity_fail_closed(tmp_path,mode):
    with peer(tmp_path/'peer',mode) as remote,client(tmp_path) as core:
        request=peer_request('first')
        began=time.monotonic();result=query(core,tmp_path,request,remaining=.25)
        assert not result['accepted'],result
        assert (remote/'entered').read_text()=='first'
        assert time.monotonic()-began<.65
        if mode=='wrong_model':assert result['reason']=='CERTIFICATE_IDENTITY_MISMATCH'
        else:assert result['reason']=='CERTIFICATION_DEADLINE'
        if mode=='late':
            time.sleep(.3)
            again=tmp_path/'second';again.mkdir();request.request_id='second'
            second=query(core,again,request)
            assert second['accepted'],second
            answer=deserialize_message(Path(second['response_path']).read_bytes(),ValidateRouteV2.Response)
            assert answer.request_id=='second'
        (tmp_path/'result.json').write_text(json.dumps(result,indent=2))


def test_cpp_direct_pinned_native_positive_and_invalid_request(tmp_path):
    manifest=json.loads((SOURCE/'manifest.json').read_text())
    request=deserialize_message(read_cdr(SOURCE,manifest['payload_inventory']['request.cdr']),ValidateRouteV2.Request)
    with NativeCertificateRuntime(BASE,tmp_path/'native',(MODEL/'model.urdf').read_text(),(MODEL/'model.srdf').read_text()):
        with client(tmp_path) as core:
            result=query(core,tmp_path,request)
            assert result['accepted'] and result['native_all_valid'],result
            negative=tmp_path/'negative';negative.mkdir();request.legs[0].n_samples=0
            rejected=query(core,negative,request)
            assert not rejected['accepted'] and rejected['capture_complete'],rejected
            assert rejected['reason'].startswith('NATIVE_CERTIFICATE_REJECTED'),rejected
            (tmp_path/'result.json').write_text(json.dumps(dict(positive=result,negative=rejected),indent=2))
