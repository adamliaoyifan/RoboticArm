"""Collector controls use real ROS publishers and the official passive CLI."""
import gzip
import importlib.util
import json
import os
from pathlib import Path
import signal
import subprocess
import time
from types import SimpleNamespace

import pytest


def test_storage_stops_at_next_box_with_existing_reserve_before_hard_cap():
    from runtime_metrics import storage_state
    assert storage_state(50,100,50,run_limit=128,campaign_limit=384,reserve=20)=='continue'
    assert storage_state(109,100,50,run_limit=128,campaign_limit=384,reserve=20)=='stop_before_next_box'
    assert storage_state(50,365,50,run_limit=128,campaign_limit=384,reserve=20)=='stop_before_next_box'
    assert storage_state(50,100,39,run_limit=128,campaign_limit=384,reserve=20)=='stop_before_next_box'
    assert storage_state(129,100,50,run_limit=128,campaign_limit=384,reserve=20)=='hard_limit'


def test_writer_limit_refuses_without_fabricating_a_record(tmp_path):
    spec=importlib.util.spec_from_file_location('runtime_metrics',Path(__file__).with_name('runtime_metrics.py'))
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    writer=module.MetricsWriter(tmp_path/'metrics',limit_bytes=160)
    writer.add('boundary',value=1)
    with pytest.raises(ValueError,match='RUNTIME_METRICS_BYTE_LIMIT'):
        writer.add('boundary',value='x'*200)
    writer.errors.append('RUNTIME_METRICS_BYTE_LIMIT')
    result=writer.close()
    rows=[json.loads(row) for row in gzip.open(tmp_path/'metrics/trace.jsonl.gz','rt')]
    assert len(rows)==1 and result['counts']=={'boundary':1}
    assert result['capture_complete'] is False


def test_official_cli_records_original_joints_feedback_and_clocks(tmp_path,monkeypatch):
    from simulation import runtime_metrics_command
    import rclpy
    from rclpy.context import Context
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from rosgraph_msgs.msg import Clock
    from control_msgs.action import FollowJointTrajectory
    monkeypatch.setenv('ROS_LOCALHOST_ONLY','1')
    monkeypatch.setenv('ROS_DOMAIN_ID','185')
    context=Context();rclpy.init(context=context,domain_id=185)
    node=rclpy.create_node('passive_metrics_fixture',context=context)
    from rclpy.executors import SingleThreadedExecutor
    executor=SingleThreadedExecutor(context=context);executor.add_node(node)
    joint_pub=node.create_publisher(JointState,'/joint_states',qos_profile_sensor_data)
    clock_pub=node.create_publisher(Clock,'/clock',qos_profile_sensor_data)
    feedback_pub=node.create_publisher(FollowJointTrajectory.Impl.FeedbackMessage,
        '/elfin_arm_controller/follow_joint_trajectory/_action/feedback',10)
    run=tmp_path/'R02/world'
    run.mkdir(parents=True)
    (tmp_path/'R01').mkdir()
    (tmp_path/'R01/closed').write_bytes(b'x'*100)
    output=run/'metrics'
    command=runtime_metrics_command(run, os.getpid(), SimpleNamespace(
        campaign_root=tmp_path, campaign_disk_limit_gib=21, case_disk_limit_gib=8,
        box_count=1, boundary_resource_stop=False))
    env=dict(os.environ,ROS_DOMAIN_ID='185',ROS_LOCALHOST_ONLY='1')
    with (tmp_path/'collector.log').open('w') as log:
        process=subprocess.Popen(command,env=env,stdout=log,stderr=subprocess.STDOUT)
        try:
            end=time.monotonic()+12.
            i=0
            while time.monotonic()<end:
                assert process.poll() is None,(tmp_path/'collector.log').read_text()
                joint=JointState();joint.header.stamp.sec=17
                joint.name=['raw_winding'];joint.position=[24.497];joint.velocity=[.2]
                joint.effort=[float('nan')]
                joint_pub.publish(joint)
                clock=Clock();clock.clock.sec=i;clock_pub.publish(clock)
                feedback=FollowJointTrajectory.Impl.FeedbackMessage()
                feedback.goal_id.uuid=[7]*16;feedback.feedback.joint_names=['raw_winding']
                feedback.feedback.actual.positions=[24.497]
                feedback.feedback.desired.positions=[24.498]
                feedback.feedback.error.positions=[.001]
                feedback_pub.publish(feedback)
                executor.spin_once(timeout_sec=.05)
                i+=1
                health=output/'health.json'
                if health.exists():
                    counts=json.loads(health.read_text())['counts']
                    if counts.get('joints',0)>5 and counts.get('fjt_feedback',0)>5 and counts.get('resources',0)>1:
                        break
            process.send_signal(signal.SIGINT);assert process.wait(timeout=10)==0
        finally:
            if process.poll() is None:process.terminate();process.wait(timeout=10)
            executor.shutdown();node.destroy_node();rclpy.shutdown(context=context)
    result=json.loads((output/'summary.json').read_text())
    assert result['capture_complete'] and result['counts']['joints']>5
    assert result['counts']['fjt_feedback']>5 and result['counts']['resources']>1
    rows=[json.loads(line) for line in gzip.open(output/'trace.jsonl.gz','rt')]
    disk=next(row for row in rows if row['kind']=='disk')
    assert disk['campaign_root']==str(tmp_path) and disk['campaign_bytes']>=disk['run_bytes']+100
    assert all(row['positions']==[24.497] and row['stamp_ns']==17_000_000_000
               for row in rows if row['kind']=='joints')
    assert all(row['effort']==[{'nonfinite_float':'nan'}] for row in rows if row['kind']=='joints')
    assert all(row['goal_uuid']==[7]*16 for row in rows if row['kind']=='fjt_feedback')


def test_readiness_requires_received_data_and_current_loaded_libraries():
    import importlib.util
    spec=importlib.util.spec_from_file_location('metrics_runner',Path(__file__).with_name('simulation.py'))
    runner=importlib.util.module_from_spec(spec);spec.loader.exec_module(runner)
    expected={'/production/libign_ros2_control-system.so':'one',
              '/production/libgz_hardware_plugins.so':'two'}
    healthy={'last_sim_ns':0,'counts':{'joints':1},'loaded_control_libraries':expected}
    assert runner.runtime_metrics_ready(healthy,expected)
    assert not runner.runtime_metrics_ready(dict(healthy,counts={}),expected)
    assert not runner.runtime_metrics_ready(dict(healthy,last_sim_ns=None),expected)
    assert not runner.runtime_metrics_ready(dict(healthy,errors=['storage']),expected)
    assert not runner.runtime_metrics_ready(dict(healthy,loaded_control_libraries={}),expected)
    assert not runner.runtime_metrics_ready(dict(healthy,loaded_control_libraries={
        **expected,'/opt/ros/libign_ros2_control-system.so':'old'}),expected)


def test_readiness_requires_actual_renderer_and_sensor_not_system_fallback():
    import importlib.util
    spec=importlib.util.spec_from_file_location('renderer_runner',Path(__file__).with_name('simulation.py'))
    runner=importlib.util.module_from_spec(spec);spec.loader.exec_module(runner)
    control={'/production/libign_ros2_control-system.so':'control',
             '/production/libgz_hardware_plugins.so':'hardware'}
    renderer={'/production/libignition-rendering6.so.6.6.4':'core',
              '/production/libignition-rendering6-ogre.so.6.6.4':'patched',
              '/production/libignition-sensors6-gpu_lidar.so.6.9.0':'indexed'}
    expected={**control,**renderer}
    healthy=dict(last_sim_ns=1,counts={'joints':1},loaded_control_libraries=expected)
    assert runner.runtime_metrics_ready(healthy,expected)
    for missing in renderer:
        loaded={path:sha for path,sha in expected.items() if path!=missing}
        assert not runner.runtime_metrics_ready(dict(healthy,loaded_control_libraries=loaded),expected)
    stale={**expected,'/usr/lib/libignition-rendering6-ogre.so.6.6.4':'distro'}
    assert not runner.runtime_metrics_ready(dict(healthy,loaded_control_libraries=stale),expected)
    changed={**expected,'/production/libignition-rendering6-ogre.so.6.6.4':'different'}
    assert not runner.runtime_metrics_ready(dict(healthy,loaded_control_libraries=changed),expected)
    stale_sensor={**expected,'/usr/lib/libignition-sensors6-gpu_lidar.so.6.9.0':'distro'}
    assert not runner.runtime_metrics_ready(dict(healthy,loaded_control_libraries=stale_sensor),expected)
    changed_sensor={**expected,'/production/libignition-sensors6-gpu_lidar.so.6.9.0':'different'}
    assert not runner.runtime_metrics_ready(dict(healthy,loaded_control_libraries=changed_sensor),expected)


def test_campaign_storage_does_not_revisit_closed_history(tmp_path):
    from runtime_metrics import CampaignStorage, tree_bytes
    old, active = tmp_path/'closed', tmp_path/'active'
    old.mkdir(); active.mkdir()
    (old/'large.bin').write_bytes(b'x'*100)
    calls = []
    def count(path):
        calls.append(path)
        return tree_bytes(path)
    meter = CampaignStorage(active, counter=count)
    assert calls == [old]
    for size in (10, 20):
        (active/'trace').write_bytes(b'x'*size)
        assert meter.sample() == (size, 100+size)
    assert calls == [old, active, active]
    (old/'large.bin').unlink()  # archival cannot increase allowed headroom
    assert meter.sample() == (20,120)
    (tmp_path/'unexpected_writer').mkdir()
    with pytest.raises(ValueError, match='CONCURRENT_CAMPAIGN_WRITER'):
        meter.sample()


def test_step_storage_budget_reports_limits_and_stops(tmp_path, monkeypatch):
    from runtime_metrics import StepStorage
    monkeypatch.setattr('runtime_metrics.shutil.disk_usage', lambda p: SimpleNamespace(free=30*1024**3))
    folder = tmp_path / 'run'
    folder.mkdir()
    (tmp_path/'closed').write_bytes(b'a'*100)
    state = {}
    meter = StepStorage(folder, state, case_bytes=20, campaign_bytes=115)
    meter.check()
    assert state['campaign_bytes'] == 100
    (folder/'steps.jsonl').write_bytes(b'x'*16)
    with pytest.raises(ValueError, match='CAMPAIGN_STORAGE_BUDGET_EXHAUSTED'):
        meter.check()
    assert state['run_bytes'] == 16 and state['campaign_bytes'] == 116
    standalone = StepStorage(folder, {}, case_bytes=15, campaign_bytes=None)
    with pytest.raises(ValueError, match='CAMPAIGN_STORAGE_BUDGET_EXHAUSTED'):
        standalone.check()
    monkeypatch.setattr('runtime_metrics.shutil.disk_usage', lambda p: SimpleNamespace(free=1))
    with pytest.raises(ValueError, match='CAMPAIGN_STORAGE_BUDGET_EXHAUSTED'):
        StepStorage(folder, {}, case_bytes=100, campaign_bytes=None).check()


def test_nested_campaign_counts_each_round_and_tracks_live_logs(tmp_path, monkeypatch):
    from runtime_metrics import CampaignStorage, StepStorage
    monkeypatch.setattr('runtime_metrics.shutil.disk_usage', lambda p: SimpleNamespace(free=30*1024**3))
    root = tmp_path/'campaign'
    for index in range(1, 11):
        run = root/f'R{index:02d}'/'world'
        run.mkdir(parents=True)
        (run/'steps').write_bytes(b'x'*10)
    (root/'campaign.log').write_bytes(b'abc')
    log = run.parent/'console.log'
    log.write_bytes(b'12')
    (root/'alias').symlink_to(run, target_is_directory=True)
    assert CampaignStorage(run).sample() == (10, 12)
    receipt = {}
    storage = StepStorage(run, receipt, case_bytes=50, campaign_bytes=105, campaign_root=root)
    storage.check()
    assert receipt['campaign_root'] == str(root)
    assert (receipt['run_bytes'], receipt['campaign_bytes']) == (10, 105)
    log.write_bytes(b'123')
    with pytest.raises(ValueError, match='CAMPAIGN_STORAGE_BUDGET_EXHAUSTED'):
        storage.check()
    assert receipt['campaign_bytes'] == 106
    (root/'R11').mkdir()
    with pytest.raises(ValueError, match='CONCURRENT_CAMPAIGN_WRITER'):
        storage.check()


def test_campaign_root_requires_resolved_strict_descendant(tmp_path):
    from runtime_metrics import CampaignStorage
    root = tmp_path/'campaign'
    root.mkdir()
    (root/'escape').symlink_to(tmp_path, target_is_directory=True)
    for run in (root, tmp_path/'campaign2/world', root/'escape/world'):
        with pytest.raises(ValueError, match='RUN_OUTSIDE_CAMPAIGN_ROOT'):
            CampaignStorage(run, campaign_root=root)


def test_step_storage_enforces_budget_during_backend_wait(tmp_path, monkeypatch):
    from runtime_metrics import StepStorage
    monkeypatch.setattr('runtime_metrics.shutil.disk_usage', lambda p: SimpleNamespace(free=30*1024**3))
    state = {}
    meter = StepStorage(tmp_path, state, case_bytes=10, campaign_bytes=None)
    meter.check()

    class Backend:
        def wait(self, timeout):
            (tmp_path/'steps.jsonl').write_bytes(b'x'*11)
            raise subprocess.TimeoutExpired('backend', timeout)

    with pytest.raises(ValueError, match='CAMPAIGN_STORAGE_BUDGET_EXHAUSTED'):
        meter.wait(Backend(), 60)
    assert state['run_bytes'] == 11 and state['samples'] == 2
