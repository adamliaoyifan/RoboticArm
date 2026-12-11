"""Replay retained acquisitions, preserving the historical snapshot and TF."""
import gzip
import hashlib
import json
import sqlite3
import numpy as np
from rclpy.serialization import deserialize_message
from rclpy.duration import Duration
from rclpy.time import Time
from rosidl_runtime_py.utilities import get_message
from tf2_ros import Buffer
from uld_occ_observer.srv import ReadCells
from occupancy_hysteresis_replay import ROOT,OUT,MODELS,Native,cloud_arrays,write_json

RUN=ROOT/'docs/status/evidence/fused_branch_eval/20261211_lidar_mid360_three_box_retest'
REVIEW=ROOT/'docs/status/evidence/fused_branch_eval/20261211_lidar_mid360_three_box_review'

def main():
    buffer=Buffer(cache_time=Duration(seconds=2000))
    clouds,receipts={},{}
    def accept(topic,raw,kind):
        if topic not in ['/tf','/tf_static','/uld_occ_observer/receipts','/luggage/observation/lidar_points']:return
        msg=deserialize_message(raw,get_message(kind))
        if topic.startswith('/tf'):
            for tf in msg.transforms:
                (buffer.set_transform_static if topic=='/tf_static' else buffer.set_transform)(tf,'retained')
        elif topic.endswith('receipts'):receipts[msg.input_stamp_ns]=msg
        else:clouds[msg.header.stamp.sec*10**9+msg.header.stamp.nanosec]=msg
    capture=RUN/'driver/observer_box3'
    data=(capture/'cdr.gzblocks').read_bytes()
    for row in map(json.loads,(capture/'index.jsonl').read_text().splitlines()):
        kind=row['ros_type'].split('.')[0]+'/msg/'+row['ros_type'].rsplit('.',1)[1]
        raw=gzip.decompress(data[row['offset']:row['offset']+row['stored_bytes']])
        assert hashlib.sha256(raw).hexdigest()==row['sha256']
        accept(row['topic'],raw,kind)
    database=RUN/'sensor_window/sensor_window_6.db3'
    con=sqlite3.connect(f'file:{database}?mode=ro',uri=True)
    types={i:(name,kind) for i,name,kind in con.execute('select id,name,type from topics')}
    for tid,raw in con.execute('select topic_id,data from messages order by timestamp,id'):
        topic,kind=types[tid];accept(topic,raw,kind)
    con.close()
    pages={}
    for row in map(json.loads,(RUN/'runtime/prepare/boundaries.jsonl').read_text().splitlines()):
        if row['boundary']!='observer_read_cells_response':continue
        raw=gzip.decompress((RUN/'runtime/prepare'/row['file']).read_bytes())
        msg=deserialize_message(raw,ReadCells.Response)
        if msg.identity.map_revision not in (2325,2616,2645,2647,2670):continue
        assert hashlib.sha256(raw).hexdigest()==row['sha256']
        pages.setdefault(msg.identity.map_revision,{})[msg.next_cursor]=msg
    snapshots={}
    for rev,parts in pages.items():
        messages=[parts[c] for c in sorted(parts)]
        snapshots[rev]={key:np.concatenate([np.asarray(getattr(m,key)) for m in messages])
                        for key in ('states','log_odds','evidence_sources')}
        assert len(snapshots[rev]['states'])==594000
    seed=snapshots[2325]
    start=pages[2325][min(pages[2325])].identity.last_integrated_stamp_ns
    selected={r['stamp_ns'] for r in json.loads((REVIEW/'cell_replay.json').read_text())['records']}
    frames=[]
    for stamp,receipt in sorted(receipts.items()):
        if stamp<=start or stamp>max(selected) or receipt.status!='INTEGRATED':continue
        cloud=clouds[stamp]
        tf=buffer.lookup_transform('container_link',cloud.header.frame_id,Time(nanoseconds=stamp))
        origin,points,labels=cloud_arrays(cloud,tf)
        frames.append((stamp,receipt,origin,points,labels))
    assert len(selected)==127 and selected.issubset({f[0] for f in frames})
    target=339300
    results={};m0_final=None
    for name,threshold in MODELS.items():
        native=Native([1.49,1.97,.53,2.117,1,.55,.985,.9],.02,threshold,seed['log_odds'],seed['evidence_sources'])
        rows=[];all_flips=window_flips=selected_flips=0;window_states=[]; checks=[];keys_match=0
        for stamp,receipt,origin,points,labels in frames:
            before=int(native.states.flat[target])
            counts=native.step(origin,points,labels)
            keys_match+=counts[:2]==[receipt.hit_keys,receipt.free_keys]
            state=int(native.states.flat[target]);rev=receipt.identity.map_revision
            selected_frame=stamp in selected
            window=2616<rev<=2645 or 2647<rev<=2670
            if selected_frame:
                all_flips+=counts[2];selected_flips+=before!=state
                rows.append(dict(stamp_ns=stamp,revision=rev,target_state=state,
                                 target_odds=float(native.odds.flat[target]),flips=counts[2]))
            if window:
                window_flips+=before!=state;window_states.append(state)
            if name=='M0' and rev in snapshots:
                snapshot=snapshots[rev];known=snapshot['evidence_sources']==1
                checks.append(dict(revision=rev,sensor_cells=int(known.sum()),
                    state_mismatches=int(np.count_nonzero(native.states.ravel()[known]!=snapshot['states'][known])),
                    max_odds_error=float(np.max(np.abs(native.odds.ravel()[known]-snapshot['log_odds'][known])))))
        if name=='M0':m0_final=native.states.copy()
        results[name]=dict(threshold=threshold,seed_revision=2325,warmup_frames=len(frames)-127,frames=127,
            receipt_key_matches=keys_match,total_frames=len(frames),target_window_flips=window_flips,
            target_127_flips=selected_flips,window_all_occupied=all(s==2 for s in window_states),
            other_cell_127_flips=all_flips-selected_flips,final_different_from_m0=int(np.count_nonzero(native.states!=m0_final)),
            normalized_sha256=native.digest(),snapshot_checks=checks,rows=rows)
        np.savez_compressed(OUT/f'three_box_{name}.npz',states=native.states,odds=native.odds,sources=native.sources)
        print(name,{k:v for k,v in results[name].items() if k!='rows'},flush=True)
        native.close()
    write_json(OUT/'three_box.json',results)
if __name__=='__main__':main()
