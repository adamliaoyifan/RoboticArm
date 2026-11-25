"""Admit product work only after actual bag bytes cover its failure pre-window.

The live subscriptions establish when to request one recorder snapshot. The
snapshot's SQLite timestamps, not graph presence or an average RTF, decide
admission. Failed readiness never launches a product unit.
"""
import json
import sqlite3
import time
from pathlib import Path

from luggage_gazebo.sensor_window_progress import (
    FAILURE_SENSOR_TOPICS, MAX_GAP_SECONDS, PRE_SECONDS, POST_SECONDS, SensorWindowProgress)

# A failure is flushed after the post interval: the cache must retain both
# sides in one continuous window, not just the ten-second prehistory.
REQUIRED_HISTORY_SECONDS = PRE_SECONDS+POST_SECONDS+MAX_GAP_SECONDS


def recorded_history(run, latest_sim_ns):
    stamps = {topic: [] for topic in FAILURE_SENSOR_TOPICS}
    for path in sorted((Path(run)/'sensor_window').glob('*.db3')):
        with sqlite3.connect('file:'+str(path)+'?mode=ro', uri=True) as connection:
            for topic in stamps:
                stamps[topic].extend(row[0] for row in connection.execute(
                    'select timestamp from messages join topics on messages.topic_id=topics.id '
                    'where topics.name=? order by timestamp', (topic,)))
    details = {}
    for topic, times in stamps.items():
        times = sorted(set(times))
        span = (times[-1]-times[0])/1e9 if times else 0.
        gap = max((b-a for a,b in zip(times,times[1:])),default=0)/1e9
        fresh = bool(times and 0 <= latest_sim_ns-times[-1] <= MAX_GAP_SECONDS*1e9)
        details[topic] = dict(samples=len(times),span_sim_s=span,maximum_gap_sim_s=gap,
                              complete=span >= REQUIRED_HISTORY_SECONDS and gap <= MAX_GAP_SECONDS and fresh)
    return dict(complete=all(row['complete'] for row in details.values()),topics=details)


def wait_capture_history(node, run, flush, *, deadline, alive, clock=time.monotonic):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Image, CameraInfo, JointState
    from tf2_msgs.msg import TFMessage

    # Retain the qualification span and samples bracketing its two endpoints.
    progress = SensorWindowProgress(retention_s=REQUIRED_HISTORY_SECONDS+2*MAX_GAP_SECONDS)
    subscriptions = []
    started = clock()
    result = dict(complete=False,reason='CAPTURE_PREHISTORY_TIMEOUT',
                  required_sim_s=REQUIRED_HISTORY_SECONDS,wall_budget_s=max(0.,deadline-started))
    try:
        subscriptions.append(node.create_subscription(Clock,'/clock',lambda msg:
            progress.clock(msg.clock.sec*10**9+msg.clock.nanosec),qos_profile_sensor_data))
        for topic, kind in zip(FAILURE_SENSOR_TOPICS,(Image,Image,CameraInfo,JointState,TFMessage)):
            subscriptions.append(node.create_subscription(kind,topic,
                lambda msg,t=topic:progress.add(t),qos_profile_sensor_data))
        start_ns = None
        while clock() < deadline and alive():
            rclpy.spin_once(node,timeout_sec=min(.05,max(0.,deadline-clock())))
            if start_ns is None:
                start_ns = progress.latest_clock_ns
            if progress.clock_reset:
                result['reason'] = 'CAPTURE_PREHISTORY_CLOCK_RESET'
                break
            # One additional maximum-gap interval lets the snapshot contain
            # both boundary samples despite different sensor phases.
            if start_ns is not None and progress.coverage(
                    start_ns+int(MAX_GAP_SECONDS*1e9),
                    start_ns+int((MAX_GAP_SECONDS+REQUIRED_HISTORY_SECONDS)*1e9))['complete']:
                receipt = flush()
                result['snapshot_receipt'] = receipt
                if receipt.get('success') is not True:
                    result['reason'] = 'CAPTURE_PREHISTORY_SNAPSHOT_FAILED'
                    break
                result.update(recorded_history(run,progress.latest_clock_ns))
                result['reason'] = '' if result['complete'] else 'CAPTURE_PREHISTORY_RECORDED_SHORT'
                break
        if not alive() and not result['complete']:
            result['reason'] = 'CAPTURE_PREHISTORY_CHILD_EXIT'
    finally:
        for subscription in subscriptions:
            node.destroy_subscription(subscription)
        result['elapsed_wall_s'] = clock()-started
        path = Path(run)/'capture_readiness.json'
        path.write_text(json.dumps(result,indent=2)+'\n')
    return result
