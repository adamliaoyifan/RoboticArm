#!/usr/bin/env python3
"""Owned, bounded offline Gazebo reference capture; never planning input.

Sample Pose_V on phase transitions and every ten seconds. Preserve original
contact examples per phase/pair. Contact absence does not prove collision freedom.
Only the owner may finish successfully; reaching a resource/time limit refuses.
"""
import argparse
from collections import deque
import gzip
import hashlib
import json
import math
import os
from pathlib import Path
import re
import select
import signal
import subprocess
import time

from reference_pose_stream import ReferencePoseStream


def atomic_json(path, value):
    temporary=path.with_suffix('.tmp')
    temporary.write_text(json.dumps(value,indent=2)+'\n')
    temporary.replace(path)


class CaptureStore:
    """One campaign allowance shared by pose, contact and tail files."""
    def __init__(self, output, byte_limit=1024**3, metadata_limit=256*1024**2):
        self.output=Path(output)
        self.byte_limit=byte_limit
        self.metadata_limit=metadata_limit
        self.bytes=0
        self.metadata_bytes=0

    def write(self, name, raw):
        packed=gzip.compress(raw,compresslevel=1,mtime=0)
        if self.bytes+len(packed)>self.byte_limit:
            raise ValueError('REFERENCE_STORAGE_LIMIT')
        (self.output/name).write_bytes(packed)
        self.bytes+=len(packed)

    def reserve_record(self, record):
        # Reserve counter growth as well as the complete variable-length names.
        size=len(json.dumps(record).encode())+128
        if self.metadata_bytes+size>self.metadata_limit:
            raise ValueError('REFERENCE_METADATA_LIMIT')
        self.metadata_bytes+=size


class ContactLedger:
    def __init__(self, output, store=None):
        self.output=Path(output)
        self.store=store or CaptureStore(output)
        self.buffer=b''
        self.tail=deque()
        self.tail_bytes=0
        self.tail_evictions=0
        self.pairs={}
        self.phase_pair_counts={}
        self.messages=0
        self.received_bytes=0

    def add(self, chunk, phase):
        self.received_bytes+=len(chunk)
        self.buffer+=chunk
        if len(self.buffer)>16*1024**2:
            raise ValueError('CONTACT_MESSAGE_BUFFER_LIMIT')
        while b'\n\n' in self.buffer:
            raw,self.buffer=self.buffer.split(b'\n\n',1)
            if not raw.strip():continue
            self.messages+=1
            self.tail.append(raw);self.tail_bytes+=len(raw)
            while len(self.tail)>100 or self.tail_bytes>16*1024**2:
                self.tail_bytes-=len(self.tail.popleft());self.tail_evictions+=1
            text=raw.decode(errors='replace')
            stamp=re.search(r'stamp \{\s*sec: (\d+)(?:\s*nsec: (\d+))?',text)
            stamp_ns=int(stamp[1])*10**9+int(stamp[2] or 0) if stamp else None
            for a,b in re.findall(r'collision1 \{(.*?)\}\s*collision2 \{(.*?)\}',text,re.S):
                names=tuple(sorted(re.search(r'name: "([^"]+)"',x)[1] for x in (a,b)))
                key=(phase,*names)
                if key not in self.pairs:
                    count=self.phase_pair_counts.get(phase,0)
                    if count>=256:raise ValueError('CONTACT_PAIR_PHASE_LIMIT')
                    name=f'{len(self.pairs):06d}_contact.txt.gz'
                    row=dict(phase=phase,objects=names,messages=0,
                        first_stamp_ns=stamp_ns,example=name,
                        example_sha256=hashlib.sha256(raw).hexdigest())
                    self.store.reserve_record(row)
                    self.store.write(name,raw)
                    self.pairs[key]=row
                    self.phase_pair_counts[phase]=count+1
                row=self.pairs[key]
                row['messages']+=1;row['last_stamp_ns']=stamp_ns

    def summary(self):
        return dict(messages=self.messages,received_bytes=self.received_bytes,
                    pairs=list(self.pairs.values()),tail_evictions=self.tail_evictions)


def current_phase(run_dir):
    manifests=sorted((run_dir/'execution').glob('*/manifest.json'),key=lambda p:p.stat().st_mtime)
    if not manifests:return 'startup'
    path=manifests[-1]
    try:
        record=json.loads(path.read_text())
        phase=path.parent.name+':'+record['phase']
        stages=[r['file'] for r in record.get('records',[]) if r['file'].endswith(('stage.json','stage.json.gz'))]
        if stages:
            data=(path.parent/stages[-1]).read_bytes()
            stage=json.loads(gzip.decompress(data) if stages[-1].endswith('.gz') else data)
            if stages[-1].endswith(('_skip_stage.json','_skip_stage.json.gz')):
                phase=path.parent.name+':'+stage['stage']+':na'
            else:
                phase+=':'+str(stage.get('next_leg_index',stage.get('index','na')))
        return phase
    except (OSError,ValueError,KeyError):return path.parent.name+':updating'


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run-dir',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--contact-topic',required=True)
    parser.add_argument('--duration-s',type=float,required=True)
    parser.add_argument('--byte-limit',type=int,default=1024**3)
    parser.add_argument('--metadata-limit',type=int,default=256*1024**2)
    args=parser.parse_args()
    if not math.isfinite(args.duration_s) or args.duration_s<=0 or min(args.byte_limit,args.metadata_limit)<=0:
        parser.error('duration and budgets must be finite and positive')
    args.output.mkdir(parents=True,exist_ok=False)
    store=CaptureStore(args.output,args.byte_limit,args.metadata_limit)
    ledger=ContactLedger(args.output,store)
    rows=[];stopped=False;error='';finished=False;tail_record=None
    pose_stream=None;pose_stream_receipt=None
    def stop_requested(*_):
        nonlocal stopped
        stopped=True
    signal.signal(signal.SIGINT,stop_requested);signal.signal(signal.SIGTERM,stop_requested)
    command=['ign','topic','-e','-t',args.contact_topic]
    started=time.time();begin=time.monotonic()
    deadline=begin+args.duration_s
    def flush():
        value=dict(ledger.summary(),schema='reference-capture-v2',pose_samples=rows,
            error=error,tail_record=tail_record,started=started,started_monotonic_ns=int(begin*10**9),
            updated=time.time(),updated_monotonic_ns=int(time.monotonic()*10**9),
            partition=os.environ.get('IGN_PARTITION',''),command=command,scope=__doc__,
            pose_stream=pose_stream_receipt,
            requested_stop=stopped,finished=finished,
            duration_s=args.duration_s,compressed_bytes=store.bytes,
            metadata_reserved_bytes=store.metadata_bytes,
            limits=dict(compressed_bytes=store.byte_limit,metadata_bytes=store.metadata_limit,
                pairs_per_phase=256,pose_period_s=10.,pose_timeout_s=3.,phase_poll_s=1.,
                pose_message_bytes=ReferencePoseStream.MESSAGE_LIMIT,
                pose_stderr_bytes=ReferencePoseStream.STDERR_LIMIT),
            capture_complete=bool(finished and stopped and ledger.messages and rows and not error
                and all(row.get('sample_complete') is True and row.get('bytes',0)>0 for row in rows)))
        atomic_json(args.output/'summary.json',value)
        atomic_json(args.output/'health.json',dict(pose_samples=len(rows),error=error,
            updated_monotonic_ns=value['updated_monotonic_ns'],finished=finished))
    process=None
    try:
        with (args.output/'contact_stderr.log').open('wb') as log:
            process=subprocess.Popen(command,stdout=subprocess.PIPE,stderr=log)
            os.set_blocking(process.stdout.fileno(),False)
            pose_stream=ReferencePoseStream(['ign','topic','-e','-t','/world/airport_loading/pose/info'])
            phase='startup';last_phase=last_pose=last_flush=0.;sampled=set()
            while not stopped:
                now=time.monotonic()
                if pose_stream.error:raise RuntimeError(pose_stream.error)
                if now>=deadline:raise RuntimeError('REFERENCE_DEADLINE_EXCEEDED')
                if now-last_phase>=1.:
                    phase=current_phase(args.run_dir);last_phase=now
                if phase not in sampled or now-last_pose>=10.:
                    sampled.add(phase);last_pose=now
                    sample_begin=time.monotonic();wall_begin=time.time()
                    sequence,raw,received_ns=pose_stream.sample(min(3.,max(.001,deadline-time.monotonic())))
                    name=f'{len(rows):06d}_pose.txt.gz'
                    row=dict(file=name,phase=phase,wall_started=wall_begin,
                        started_monotonic_ns=int(sample_begin*10**9),
                        finished_monotonic_ns=int(time.monotonic()*10**9),
                        exit_code=None,bytes=len(raw),stream_sequence=sequence,
                        transport='persistent_pose_stream',stream_pid=pose_stream.process.pid,
                        sample_complete=False,
                        received_monotonic_ns=received_ns,
                        sha256=hashlib.sha256(raw).hexdigest())
                    store.reserve_record(row);store.write(name,raw);rows.append(row)
                    from luggage_gazebo.pose_text import PoseTextDecoder
                    decoder=PoseTextDecoder()
                    samples=[]
                    for line in raw.decode().splitlines():samples.extend(decoder.feed_line(line))
                    decoder.finish()
                    if decoder.errors or decoder.counts['headers']!=1 or not samples:
                        raise RuntimeError('REFERENCE_POSE_FRAME_INVALID')
                    row['sample_complete']=True
                    flush();last_flush=now
                ready,_,_=select.select([process.stdout],[],[],.2)
                if ready:
                    chunk=os.read(process.stdout.fileno(),262144)
                    if not chunk:
                        if process.poll() is not None:
                            if stopped:break
                            raise RuntimeError('CONTACT_STREAM_EXIT')
                    else:ledger.add(chunk,phase)
                if now-last_flush>=5.:flush();last_flush=now
    except subprocess.TimeoutExpired:error='REFERENCE_POSE_READ_TIMEOUT'
    except Exception as exc:error=type(exc).__name__+':'+str(exc)
    finally:
        if pose_stream is not None:
            pose_stream_receipt=pose_stream.stop()
            error=error or pose_stream.error
            try:
                for name,raw in (('pose_stderr.txt.gz',bytes(pose_stream.stderr)),
                                 ('pose_partial_tail.txt.gz',pose_stream.buffer),
                                 ('pose_latest_frame.txt.gz',pose_stream.latest[1] if pose_stream.latest else b'')):
                    store.write(name,raw)
                    pose_stream_receipt[name]=dict(bytes=len(raw),sha256=hashlib.sha256(raw).hexdigest())
            except Exception as exc:error=error or type(exc).__name__+':'+str(exc)
        if process is not None:
            process.terminate()
            try:process.wait(timeout=3.)
            except subprocess.TimeoutExpired:process.kill();process.wait()
        try:
            raw=b'\n\n'.join(ledger.tail)
            store.write('last_contacts.txt.gz',raw)
            tail_record=dict(file='last_contacts.txt.gz',bytes=len(raw),sha256=hashlib.sha256(raw).hexdigest())
        except Exception as exc:error=error or type(exc).__name__+':'+str(exc)
        finished=True;flush()
    return 0 if stopped and not error and rows and ledger.messages else 1


if __name__=='__main__':raise SystemExit(main())
