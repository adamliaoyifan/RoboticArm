"""Admit product work only after actual bag bytes cover its failure pre-window.

The live subscriptions establish when to request one recorder snapshot. The
snapshot's SQLite timestamps, not graph presence or an average RTF, decide
admission. Failed readiness never launches a product unit.
"""
import json
import sqlite3
import time
from pathlib import Path

from luggage_sim_runtime.sensor_window_progress import (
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
        # An early startup gap must not poison a later complete window. Keep
        # the newest contiguous suffix, with the same span/gap/freshness bar.
        split = max((i+1 for i,(a,b) in enumerate(zip(times,times[1:]))
                     if b-a > MAX_GAP_SECONDS*1e9),default=0)
        current = times[split:]
        span = (current[-1]-current[0])/1e9 if current else 0.
        gap = max((b-a for a,b in zip(current,current[1:])),default=0)/1e9
        fresh = bool(times and 0 <= latest_sim_ns-times[-1] <= MAX_GAP_SECONDS*1e9)
        details[topic] = dict(samples=len(times),span_sim_s=span,maximum_gap_sim_s=gap,
                              suffix_samples=len(current),discarded_prefix_samples=split,
                              complete=span >= REQUIRED_HISTORY_SECONDS and gap <= MAX_GAP_SECONDS and fresh)
    return dict(complete=all(row['complete'] for row in details.values()),topics=details)


def wait_capture_history(node, run, flush, *, deadline, alive, clock=time.monotonic,
                         diagnostic_flush=None):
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
        while clock() < deadline and alive():
            rclpy.spin_once(node,timeout_sec=min(.05,max(0.,deadline-clock())))
            if progress.clock_reset:
                result['reason'] = 'CAPTURE_PREHISTORY_CLOCK_RESET'
                break
            # Reevaluate a current window after warmup; never keep waiting on
            # an initial gap which has already aged out of bounded history.
            latest = progress.latest_clock_ns
            if latest is None:
                continue
            end_ns = latest-int(MAX_GAP_SECONDS*1e9)
            coverage = progress.coverage(end_ns-int(REQUIRED_HISTORY_SECONDS*1e9),end_ns)
            result['subscription_window'] = coverage
            if coverage['complete']:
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
    except Exception as error:
        result['reason'] = 'CAPTURE_PREHISTORY_ERROR:'+type(error).__name__+':'+str(error)
        raise
    finally:
        latest = progress.latest_clock_ns or 0
        result['final_subscription_window'] = progress.coverage(
            latest-int((REQUIRED_HISTORY_SECONDS+MAX_GAP_SECONDS)*1e9),
            latest-int(MAX_GAP_SECONDS*1e9))
        # Failure evidence does not convert a failed gate to success. Keep the
        # original reason and make at most one additional owned snapshot call
        # only when no admission snapshot was attempted.
        if not result['complete'] and 'snapshot_receipt' not in result and diagnostic_flush is not None:
            try:
                result['diagnostic_snapshot_receipt'] = diagnostic_flush()
            except Exception as error:
                result['diagnostic_snapshot_receipt'] = dict(success=False,
                    reason=type(error).__name__+':'+str(error))
        for subscription in subscriptions:
            node.destroy_subscription(subscription)
        result['elapsed_wall_s'] = clock()-started
        path = Path(run)/'capture_readiness.json'
        path.write_text(json.dumps(result,indent=2)+'\n')
    return result


def main():
    """Read-only replay of the same SQLite admission guard used by the owner."""
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',type=Path,required=True)
    parser.add_argument('--latest-sim-ns',type=int,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    run = args.run.parent if args.run.is_file() else args.run
    try:
        result = recorded_history(run,args.latest_sim_ns)
    except (OSError,sqlite3.DatabaseError) as error:
        result = dict(complete=False,topics={},input_error=type(error).__name__+':'+str(error))
    result.update(verdict='PASS' if result['complete'] else 'INCOMPLETE',
                  reasons=[] if result['complete'] else
                  ['CAPTURE_PREHISTORY_INPUT_ERROR' if 'input_error' in result else 'CAPTURE_PREHISTORY_RECORDED_SHORT'])
    with args.output.open('x') as stream:json.dump(result,stream,indent=2)
    return 0 if result['complete'] else 1


if __name__=='__main__':raise SystemExit(main())
