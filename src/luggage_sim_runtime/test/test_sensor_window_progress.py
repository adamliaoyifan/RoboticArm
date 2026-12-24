"""Measured sim-time waits stay bounded when clocks slow, pause or reset."""
from types import SimpleNamespace as NS

import pytest

from luggage_sim_runtime.sensor_window_progress import (
    FAILURE_SENSOR_TOPICS, SensorWindowProgress, wait_for_window)
from test_operation_sim_driver import driver_module


def add_all(progress, stamp, *, omit=None):
    progress.clock(int(stamp*1e9))
    for topic in FAILURE_SENSOR_TOPICS:
        if topic!=omit:progress.add(topic)


@pytest.mark.parametrize('rtf,missing,reset,complete',[
    (1.,None,False,True),(.25,None,False,True),(.1,None,False,False),
    (0.,None,False,False),(1.,FAILURE_SENSOR_TOPICS[0],False,False),
    (1.,None,True,False)])
def test_progress_requires_each_topic_and_real_clock_interval(rtf,missing,reset,complete):
    progress=SensorWindowProgress();add_all(progress,0.)
    now=[0.]
    def step(seconds):
        now[0]+=seconds
        add_all(progress,now[0]*rtf,omit=missing)
        if reset and now[0]>.5:progress.clock(0)
    result=wait_for_window(progress,0,5.,25.,step=step,clock=lambda:now[0])
    assert result['complete'] is complete
    assert now[0]<=25.+1e-9
    if complete:assert now[0]*rtf>=5.
    if reset:assert result['clock_reset']


def test_bounded_history_retains_bracketing_samples_but_not_an_old_gap():
    progress=SensorWindowProgress()
    for stamp in [0.,3.,*range(4,50)]:add_all(progress,stamp)
    assert progress.coverage(38_000_000_000,48_000_000_000)['complete']
    assert all(len(rows)<=18 for rows in progress.stamps.values())


def test_driver_records_missing_post_window_instead_of_overwriting_product_reason(monkeypatch):
    module=driver_module();records=[]
    progress=SensorWindowProgress();add_all(progress,10.)
    monkeypatch.setattr(module,'wait_for_window',lambda *a,**kw:dict(complete=False,clock_reset=False))
    owner=NS(sensor_window_progress=progress,args=NS(failure_hold_s=25.),
             record=lambda name,raw:records.append((name,raw)))
    assert module.OperationSimDriver.hold_failure_capture(owner)['complete'] is False
    assert records[0][0]=='failure_capture_wait.json'


def test_source_stamps_progress_while_clock_callback_lags_and_boundary_is_conservative():
    progress=SensorWindowProgress()
    progress.clock(0)
    for second in range(7):
        for topic in FAILURE_SENSOR_TOPICS:progress.add(topic,second*10**9)
    result=progress.coverage(0,5*10**9)
    assert result['complete']
    assert result['latest_clock_ns']==0
    assert progress.boundary_ns()==6*10**9


def test_real_missing_source_topic_is_not_replaced_by_advancing_clock():
    progress=SensorWindowProgress()
    for second in range(7):
        progress.clock(second*10**9)
        for topic in FAILURE_SENSOR_TOPICS[1:]:progress.add(topic,second*10**9)
    result=progress.coverage(0,5*10**9)
    assert not result['complete']
    assert result['topics'][FAILURE_SENSOR_TOPICS[0]]['samples']==0


def test_source_stamps_do_not_waive_missing_clock():
    progress=SensorWindowProgress()
    for second in range(7):
        for topic in FAILURE_SENSOR_TOPICS:progress.add(topic,second*10**9)
    result=progress.coverage(0,5*10**9)
    assert not result['complete'] and result['clock_missing']
