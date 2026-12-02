"""Actual recorded bytes, not subscription activity, decide prehistory."""
import sqlite3

import pytest

from capture_readiness import recorded_history
from failure_window import REQUIRED_TOPICS


@pytest.mark.parametrize('damage',['healthy','short','topic','gap','stale','future'])
def test_recorded_window_requires_every_topic_and_clock_bounds(tmp_path,damage):
    folder=tmp_path/'sensor_window';folder.mkdir()
    with sqlite3.connect(folder/'window.db3') as db:
        db.executescript('create table topics(id integer primary key,name text);create table messages(topic_id integer,timestamp integer);')
        for index,topic in enumerate(REQUIRED_TOPICS):
            if damage=='topic' and index==0:continue
            db.execute('insert into topics values(?,?)',(index,topic))
            stamps=range(0,17_000_000_000,100_000_000)
            if damage=='short':stamps=range(1_500_000_000,17_000_000_000,100_000_000)
            if damage=='gap':stamps=[s for s in stamps if not 3_000_000_000<s<6_000_000_000]
            db.executemany('insert into messages values(?,?)',[(index,s) for s in stamps])
    result=recorded_history(tmp_path,20_000_000_000 if damage=='stale' else
                            15_000_000_000 if damage=='future' else 17_000_000_000)
    assert result['complete'] is (damage=='healthy')


@pytest.mark.parametrize('damage',['healthy','missing_topic','paused','reset','snapshot','recorded_short','child_exit'])
def test_runner_waits_for_recorded_history_before_admitting_work(tmp_path,monkeypatch,damage):
    from types import SimpleNamespace as NS
    import rclpy
    from capture_readiness import wait_capture_history
    now=[0.];callbacks={};closed=[];flushes=[];diagnostics=[]
    class Node:
        def create_subscription(self,kind,topic,callback,qos):
            callbacks[topic]=callback
            return topic
        def destroy_subscription(self,topic):closed.append(topic)
    def spin(node,timeout_sec):
        now[0]+=timeout_sec
        sim=0 if damage=='paused' else int(round(now[0]*10*1e9))
        if damage=='reset' and now[0]>.2:sim=0
        callbacks['/clock'](NS(clock=NS(sec=sim//10**9,nanosec=sim%10**9)))
        for topic in REQUIRED_TOPICS:
            if damage!='missing_topic' or topic!=REQUIRED_TOPICS[0]:callbacks[topic](None)
    monkeypatch.setattr(rclpy,'spin_once',spin)
    def flush():
        flushes.append(now[0])
        if damage=='snapshot':return dict(success=False)
        folder=tmp_path/'sensor_window';folder.mkdir()
        with sqlite3.connect(folder/'window.db3') as db:
            db.executescript('create table topics(id integer primary key,name text);create table messages(topic_id integer,timestamp integer);')
            for index,topic in enumerate(REQUIRED_TOPICS):
                db.execute('insert into topics values(?,?)',(index,topic))
                start=5_000_000_000 if damage=='recorded_short' else 0
                db.executemany('insert into messages values(?,?)',
                    [(index,t) for t in range(start,int(round(now[0]*10*1e9))+1,100_000_000)])
        return dict(success=True)
    result=wait_capture_history(Node(),tmp_path,flush,deadline=2.,
        alive=lambda:damage!='child_exit',clock=lambda:now[0],
        diagnostic_flush=lambda:diagnostics.append(now[0]) or dict(success=True))
    assert result['complete'] is (damage=='healthy')
    assert len(closed)==6
    assert len(flushes)==int(damage in ('healthy','snapshot','recorded_short'))
    assert len(diagnostics)==int(damage in ('missing_topic','paused','reset','child_exit'))
    assert 'final_subscription_window' in result
    if diagnostics:
        assert result['diagnostic_snapshot_receipt']['success']
        assert not result['complete']  # A diagnostic flush never admits work.
    assert now[0]<=2.+1e-8
    assert (tmp_path/'capture_readiness.json').exists()


@pytest.mark.parametrize('kind',['late_topic','early_gap','persistent_gap'])
def test_startup_history_uses_a_current_contiguous_window(tmp_path,monkeypatch,kind):
    from types import SimpleNamespace as NS
    import rclpy
    from capture_readiness import wait_capture_history
    now=[0.];callbacks={};observed={t:[] for t in REQUIRED_TOPICS}
    class Node:
        def create_subscription(self,kind,topic,callback,qos):callbacks[topic]=callback;return topic
        def destroy_subscription(self,topic):pass
    def spin(node,timeout_sec):
        now[0]+=timeout_sec;stamp=int(round(now[0]*10*1e9))
        callbacks['/clock'](NS(clock=NS(sec=stamp//10**9,nanosec=stamp%10**9)))
        for topic in REQUIRED_TOPICS:
            if topic==REQUIRED_TOPICS[0]:
                if kind=='late_topic' and stamp<5_000_000_000:continue
                if kind=='early_gap' and 3_000_000_000<stamp<5_500_000_000:continue
                if kind=='persistent_gap' and stamp%5_000_000_000<2_000_000_000:continue
            callbacks[topic](None);observed[topic].append(stamp)
    monkeypatch.setattr(rclpy,'spin_once',spin)
    def flush():
        folder=tmp_path/'sensor_window';folder.mkdir()
        with sqlite3.connect(folder/'window.db3') as db:
            db.executescript('create table topics(id integer primary key,name text);create table messages(topic_id integer,timestamp integer);')
            for index,topic in enumerate(REQUIRED_TOPICS):
                db.execute('insert into topics values(?,?)',(index,topic))
                db.executemany('insert into messages values(?,?)',[(index,t) for t in observed[topic]])
        return dict(success=True)
    result=wait_capture_history(Node(),tmp_path,flush,deadline=3.,alive=lambda:True,clock=lambda:now[0])
    assert result['complete'] is (kind!='persistent_gap'),result
    assert now[0]<=3.+1e-8


def test_failed_diagnostic_flush_preserves_original_admission_failure(tmp_path):
    from capture_readiness import wait_capture_history
    class Node:
        def create_subscription(self,kind,topic,callback,qos):return topic
        def destroy_subscription(self,topic):pass
    def broken():raise RuntimeError('controlled snapshot unavailable')
    result=wait_capture_history(Node(),tmp_path,broken,deadline=0.,alive=lambda:True,
        clock=lambda:0.,diagnostic_flush=broken)
    assert not result['complete'] and result['reason']=='CAPTURE_PREHISTORY_TIMEOUT'
    assert result['diagnostic_snapshot_receipt']==dict(success=False,
        reason='RuntimeError:controlled snapshot unavailable')
