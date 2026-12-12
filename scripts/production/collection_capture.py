"""Optional collection gate and release snapshots; no robot/map commands.

The runner owns the recorder. Snapshot ACK is not proof of window coverage.
Actual closed bag timestamps are audited independently. No retries on ambiguous
snapshot calls, no added observation motion, and at most five release triggers.
"""
import hashlib
import json
from pathlib import Path
import time


def save(path, value):
    temporary = path.with_suffix('.pending')
    temporary.write_text(json.dumps(value, indent=2)+'\n')
    temporary.replace(path)


def capture_graph_contract(node, topics, output, *, duration_s=5., inactive_topics=None):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rosidl_runtime_py.utilities import get_message
    from rosidl_runtime_py import get_interface_path
    subscriptions=[]; samples={topic:[] for topic in topics}; errors=[]
    inactive_topics=inactive_topics or {}
    started=time.monotonic(); result={}
    def endpoint(info):
        q=info.qos_profile
        return dict(node_name=info.node_name, node_namespace=info.node_namespace,
            topic_type=info.topic_type, endpoint_gid=list(info.endpoint_gid),
            qos={key:int(getattr(q,key)) for key in ('history','depth','reliability','durability','liveliness')},
            duration_ns={key:getattr(q,key).nanoseconds for key in
                         ('deadline','lifespan','liveliness_lease_duration')})
    try:
        for topic in topics:
            pubs=node.get_publishers_info_by_topic(topic)
            subs=node.get_subscriptions_info_by_topic(topic)
            types=sorted({p.topic_type for p in pubs})
            row=dict(publishers=[endpoint(p) for p in pubs],subscribers=[endpoint(s) for s in subs],
                     types=types,dds_type_hash=None,dds_type_hash_reason='not exposed by Humble graph API')
            result[topic]=row
            if topic in inactive_topics:
                row['inactive_reason']=inactive_topics[topic]
                if pubs:errors.append('UNEXPECTED_INACTIVE_TOPIC_PUBLISHER:'+topic)
                continue
            if len(types)!=1:
                errors.append('EXPECTED_ONE_TYPE:'+topic);continue
            path=Path(get_interface_path(types[0]))
            row['interface_file']=str(path);row['interface_sha256']=hashlib.sha256(path.read_bytes()).hexdigest()
            subscriptions.append(node.create_subscription(get_message(types[0]),topic,
                lambda raw,t=topic:samples[t].append(time.monotonic_ns()),qos_profile_sensor_data,raw=True))
        until=time.monotonic()+duration_s
        while time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.05)
    finally:
        for subscription in subscriptions:node.destroy_subscription(subscription)
        for topic,times in samples.items():
            span=(times[-1]-times[0])/1e9 if len(times)>1 else 0.
            result.setdefault(topic,{}).update(sample_count=len(times),arrival_clock='host_monotonic',
                sample_span_s=span,arrival_hz=(len(times)-1)/span if span else None,
                maximum_gap_s=max((b-a for a,b in zip(times,times[1:])),default=0)/1e9)
        report=dict(schema='placement-capture-contract-v1',topics=result,errors=errors,
            complete=not errors,elapsed_s=time.monotonic()-started,
            sampling_scope='5s raw subscription; rate is arrival rate, not source timestamp rate')
        save(Path(output),report)
    if errors:raise ValueError('COLLECTION_GRAPH_CONTRACT_INCOMPLETE:'+','.join(errors))
    return report


class ReleaseSnapshots:
    def __init__(self,run,flush,*,max_releases=5):
        self.run=Path(run);self.flush=flush;self.max_releases=max_releases
        self.triggers={};self.finished=set();self.errors=[];self.read_errors=0
        self.emit_wall_s=0.;self.emit_cpu_s=0.

    def _save(self):
        save(self.run/'release_snapshots.json',dict(schema='placement-release-snapshots-v1',
            triggers=list(self.triggers.values()),errors=self.errors,read_errors=self.read_errors,
            complete=not self.errors and all(t.get('success') is True for t in self.triggers.values()),
            recorder_poll_wall_s=self.emit_wall_s,recorder_poll_cpu_s=self.emit_cpu_s,
            scope='release request boundary; sim trigger is polling observation, not interpolated release time'))

    def poll(self):
        began,processor=time.monotonic(),time.process_time()
        try:self._poll()
        finally:
            self.emit_wall_s+=time.monotonic()-began
            self.emit_cpu_s+=time.process_time()-processor

    def _poll(self):
        try:
            health=json.loads((self.run/'metrics/health.json').read_text())
            sim=health['last_sim_ns']
            if type(sim) is not int:return
        except (OSError,ValueError,KeyError):self.read_errors+=1;return
        for path in sorted((self.run/'runtime/execution').glob('*/manifest.json')):
            key=str(path.relative_to(self.run))
            if key in self.finished:continue
            try:records=json.loads(path.read_text())['records']
            except (OSError,ValueError,KeyError):self.read_errors+=1;continue
            release=next((r for r in records if r['file'].endswith('_confirm_release_request.gz')),None)
            if release is None:continue
            if key not in self.triggers:
                if len(self.triggers)>=self.max_releases:
                    self.errors.append('RELEASE_SNAPSHOT_LIMIT');self.finished.add(key);self._save();continue
                self.triggers[key]=dict(manifest=key,release=release,observed_sim_ns=sim,
                    observed_monotonic_ns=time.monotonic_ns(),post_sim_ns=sim+6_000_000_000,
                    success=None)
                self._save()
            trigger=self.triggers[key]
            if sim>=trigger['post_sim_ns']:
                self.finished.add(key)  # Claim before RPC; never retry unknown ACK.
                trigger['release_response']=next((r for r in records if r['file'].endswith('_confirm_release_response.gz')),None)
                trigger['flush_sim_ns']=sim;trigger['flush_monotonic_ns']=time.monotonic_ns()
                try:trigger.update(self.flush())
                except Exception as error:trigger.update(success=False,reason=type(error).__name__+':'+str(error))
                if trigger.get('success') is not True:self.errors.append('RELEASE_SNAPSHOT_FAILED:'+key)
                self._save()

    def finish(self):
        self.poll();self._save()
        return json.loads((self.run/'release_snapshots.json').read_text())


def decision_report(folder):
    """Audit one closed request without loading a ROS node or running planning."""
    from luggage_planning.joint_operation.decision_window import read_decisions, replay_native
    rows = read_decisions(folder)
    return dict(request_id=rows[0]['request_id'], complete=True, windows=[
        dict(decision_schema=row['decision_schema'], cursor_digest_bound='cursor_sha256' in row,
             window_sha256=row['window_sha256'], batch_index=row['batch_index'],
             native_order=row['native_order'], restored=replay_native(row),
             policy_order=row['policy_order'], dispatched=row['dispatched'],
             pending=row['pending'], exhausted=row['exhausted'],
             certificates=row['certificate_decisions']) for row in rows])


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description='Verify a closed position collection.')
    parser.add_argument('--decisions', required=True, type=Path,
                        help='request folder with events.jsonl and health.json')
    args = parser.parse_args()
    try:
        print(json.dumps(decision_report(args.decisions), allow_nan=False))
    except ValueError as error:
        print(json.dumps(dict(complete=False, error=str(error))))
        raise SystemExit(1)
