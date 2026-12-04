import json
from pathlib import Path
import pytest
from collection_capture import ReleaseSnapshots


def write(path,value):
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(value))


@pytest.mark.parametrize('ack',[True,False,'exception'])
def test_release_waits_for_post_interval_and_never_retries(tmp_path,ack):
    calls=[]
    def flush():
        calls.append(True)
        if ack=='exception':raise TimeoutError('lost ACK')
        return dict(success=ack)
    monitor=ReleaseSnapshots(tmp_path,flush)
    health=tmp_path/'metrics/health.json'
    manifest=tmp_path/'runtime/execution/a/manifest.json'
    release=dict(file='001_confirm_release_request.gz',sha256='source',monotonic_ns=22)
    write(health,dict(last_sim_ns=100));write(manifest,dict(records=[release]))
    monitor.poll();monitor.poll();assert not calls
    write(health,dict(last_sim_ns=6000000100));monitor.poll();monitor.poll()
    report=monitor.finish();assert len(calls)==1
    assert report['triggers'][0]['release']==release
    assert report['complete']==(ack is True)


def test_missing_and_late_release_never_fabricates_complete_window(tmp_path):
    monitor=ReleaseSnapshots(tmp_path,lambda:dict(success=True))
    monitor.poll();write(tmp_path/'metrics/health.json',dict(last_sim_ns=1))
    write(tmp_path/'runtime/execution/a/manifest.json',dict(records=[dict(file='1_confirm_release_request.gz')]))
    report=monitor.finish();assert not report['complete']
    assert report['triggers'][0]['success'] is None


def test_release_cap_does_not_flush_more(tmp_path):
    calls=[];monitor=ReleaseSnapshots(tmp_path,lambda:calls.append(1) or dict(success=True),max_releases=1)
    write(tmp_path/'metrics/health.json',dict(last_sim_ns=1))
    for key in ('a','b'):
        write(tmp_path/f'runtime/execution/{key}/manifest.json',dict(records=[dict(file='1_confirm_release_request.gz')]))
    monitor.poll();write(tmp_path/'metrics/health.json',dict(last_sim_ns=7000000000));monitor.poll()
    assert calls==[1];assert not monitor.finish()['complete']


@pytest.mark.parametrize('inactive,has_publisher,passes',[(False,False,False),(True,False,True),(True,True,False),(False,True,True)])
def test_graph_contract_distinguishes_inactive_from_missing(tmp_path,inactive,has_publisher,passes):
    from types import SimpleNamespace
    from rclpy.qos import qos_profile_sensor_data
    from collection_capture import capture_graph_contract
    info=SimpleNamespace(node_name='source',node_namespace='/',topic_type='std_msgs/msg/String',
        endpoint_gid=[0]*16,qos_profile=qos_profile_sensor_data)
    node=SimpleNamespace(get_publishers_info_by_topic=lambda t:[info] if has_publisher else [],
        get_subscriptions_info_by_topic=lambda t:[],create_subscription=lambda *a,**k:object(),
        destroy_subscription=lambda s:None)
    kwargs=dict(duration_s=0.,inactive_topics={'/topic':'not instantiated in frozen route'} if inactive else {})
    if passes:
        assert capture_graph_contract(node,['/topic'],tmp_path/'graph.json',**kwargs)['complete']
    else:
        with pytest.raises(ValueError,match='CONTRACT_INCOMPLETE'):
            capture_graph_contract(node,['/topic'],tmp_path/'graph.json',**kwargs)
        assert not json.loads((tmp_path/'graph.json').read_text())['complete']
