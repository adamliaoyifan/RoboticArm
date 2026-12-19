"""No controller, device or field DDS graph needed."""
import json
import signal
import subprocess
import sys
from types import SimpleNamespace as Row

import pytest
from rclpy.qos import qos_profile_sensor_data, QoSProfile
from packing_review import study_launch as launch
from packing_review.study_operator import wait_summary, bind_graph
from packing_review.study_dashboard import load_summary
from packing_review.study_web import LocalWeb, serve
from luggage_msgs.msg import StudyView


@pytest.fixture(autouse=True)
def private_registry(tmp_path, monkeypatch):
    monkeypatch.setenv('XDG_RUNTIME_DIR', str(tmp_path))


@pytest.mark.parametrize('key', ['checkpoint','revision','domain','model','run'])
def test_mixed_sources(key):
    pin = dict(checkpoint='a', revision=1948, domain=169, model='b', run='/local')
    with launch.register('local', pin):
        assert launch.matching('local', pin) == pin
        with pytest.raises(ValueError, match='MISMATCH '+key):
            launch.matching('local', dict(pin, **{key:'stale'}))
    with pytest.raises(ValueError, match='NOT_RUNNING'):
        launch.active('local')


def test_ctrl_c_restart_and_duplicate(tmp_path):
    script = """from packing_review.study_launch import register
from signal import pause
with register('web', {'run':'active'}):
    print('ready',flush=True)
    pause()
"""
    child = subprocess.Popen([sys.executable,'-B','-c',script],stdout=subprocess.PIPE,stderr=subprocess.PIPE)
    try:
        assert child.stdout.readline() == b'ready\n'
        with pytest.raises(ValueError, match='ALREADY_RUNNING'):
            with launch.register('web', dict(run='replacement')):
                pytest.fail('duplicate')
        assert launch.active('web')['run'] == 'active'
    finally:
        child.send_signal(signal.SIGINT)
        child.wait(timeout=5)
    with launch.register('web',dict(run='new')):
        assert launch.active('web')['run'] == 'new'


def test_socket_rebind(tmp_path):
    web = LocalWeb(tmp_path)
    assert web.read().state == 'WAITING'
    for session in ('a','b'):
        with serve(tmp_path, Row(read=lambda:StudyView(session_id=session))):
            assert web.read().session_id == session
        assert web.read().state == 'WAITING'


def test_service_deadline_cancels_wait():
    from concurrent.futures import Future
    future = Future()
    with pytest.raises(TimeoutError, match='SERVICE_TIMEOUT'):
        wait_summary(future, .01)
    assert future.cancelled()


@pytest.mark.parametrize('case,reason', [
    ('ok',None), ('duplicate','UNIQUE_PUBLISHER'), ('topic','INCOMPATIBLE_QOS'),
    ('service','COMPATIBLE_STUDY_SERVICE'), ('two_servers','COMPATIBLE_STUDY_SERVICE')])
def test_graph(case,reason):
    owners = [('plane_study','/')] * (2 if case=='two_servers' else 1)
    def publishers(topic):
        bad = case == 'topic' and topic=='/joint_states'
        return [Row(qos_profile=qos_profile_sensor_data if bad else QoSProfile(depth=1))] * (
            2 if case=='duplicate' else 1)
    node = Row(get_node_names_and_namespaces=lambda:owners, get_publishers_info_by_topic=publishers,
               get_service_names_and_types_by_node=lambda *_:[('/g10/study/prepare',['luggage_msgs/srv/PrepareStudy'])])
    client = Row(service_is_ready=lambda:case!='service')
    if reason:
        with pytest.raises(ValueError, match=reason):
            bind_graph(node, client)
    else:
        bind_graph(node, client)


def test_report_wrong_mask_or_missing_legs(tmp_path):
    data = dict(request_id='req',session_id='page',version=2,face_id='1',mask_sha256='wrong',
                diagnostic='STUDY_VERIFIED',directions=[])
    folder = tmp_path/('0'*64)
    folder.mkdir()
    result = Row(visualization_ref=folder.name+'/summary.json',diagnostic=data['diagnostic'],segments=[])
    view = Row(session_id='page',version=2,selected=Row(face_id='1',mask_sha256='current'))
    for mask, error in [('wrong','STALE_SUMMARY'),('current','INCOMPLETE_STUDY_REPORT')]:
        (folder/'summary.json').write_text(json.dumps(dict(data,mask_sha256=mask)))
        with pytest.raises(ValueError,match=error):
            load_summary(tmp_path,view,result,'req')


def test_site_second_box_disabled():
    result = subprocess.run(['deployment_ws/scripts/packing.sh','g10','2','--plane-study','--check'],
                            capture_output=True,text=True,timeout=10)
    assert result.returncode == 2 and 'invalid choice' in result.stderr


def test_wrong_overlay(monkeypatch,tmp_path):
    launch.installed()
    monkeypatch.setattr(launch,'ROOT',tmp_path)
    with pytest.raises(ValueError,match='OVERLAY_MISMATCH'):
        launch.installed()


def test_wrong_profile():
    import study_capture
    with pytest.raises(ValueError,match='PROFILE_DIGEST'):
        study_capture.fixed_profile(Row(args=Row(stationary_window_ms=500, stationary_tolerance_rad=.001,
            max_age_ms=10000,service_timeout_s=20,prepare_budget_s=30),launch={}))
