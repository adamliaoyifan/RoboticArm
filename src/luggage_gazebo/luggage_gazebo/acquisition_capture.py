"""Passive, acquisition-keyed perception evidence; never feeds the detector."""
from collections import OrderedDict, deque
import gzip
import hashlib
import json
from pathlib import Path
import threading
import time


RGB_TOPIC = '/luggage/preprocessed/camera/color/image'
# User accepts the 67ms observed gap: ceil one 15Hz period to whole milliseconds.
RGB_MAX_OFFSET_NS = 67_000_000
RGB_ASSOCIATION_POLICY = 'rgb-nearest-15hz-v1'
SELECTED_INPUT_TOPICS = (
    RGB_TOPIC, '/luggage/preprocessed/camera/depth/image',
    '/luggage/preprocessed/camera/depth/camera_info',
    '/luggage/semantic/mask', '/luggage/semantic/instance_mask',
    '/luggage/semantic/cargo_points')


def select_rgb_record(records, stamp_ns, *, policy=RGB_ASSOCIATION_POLICY):
    """Choose retained RGB context, never relabel it as an exact consumed input.

    Only already-received records participate. Earlier wins an equal-distance
    tie; a duplicate at the chosen stamp is ambiguous rather than arbitrary.
    Other sensors never use this association rule.
    """
    if policy not in ('exact', RGB_ASSOCIATION_POLICY):
        raise ValueError('UNKNOWN_RGB_ASSOCIATION_POLICY')
    bound = 0 if policy == 'exact' else RGB_MAX_OFFSET_NS
    candidates = [row for row in records if row['topic'] == RGB_TOPIC
                  and abs(row['acquisition_stamp_ns']-stamp_ns) <= bound]
    if not candidates:
        return None
    chosen = min(candidates, key=lambda row: (
        abs(row['acquisition_stamp_ns']-stamp_ns), row['acquisition_stamp_ns']))
    if sum(row['acquisition_stamp_ns'] == chosen['acquisition_stamp_ns']
           for row in candidates) != 1:
        raise ValueError('SELECTED_RGB_NOT_UNIQUE')
    return chosen


def rgb_association(record, stamp_ns, *, policy=RGB_ASSOCIATION_POLICY):
    return dict(policy=policy, file=record['file'],
                acquisition_stamp_ns=stamp_ns,
                rgb_stamp_ns=record['acquisition_stamp_ns'],
                offset_ns=record['acquisition_stamp_ns']-stamp_ns,
                max_offset_ns=0 if policy == 'exact' else RGB_MAX_OFFSET_NS,
                exact=record['acquisition_stamp_ns'] == stamp_ns,
                role='associated RGB context; not proof of consumed segmentation RGB')


class AcquisitionCapture:
    """Retain bounded input bytes, export the actual selected detection window.

    The receipt distinguishes exact-acquisition completeness from recent-window
    history. It cannot reconstruct older retained extrema or missing messages.
    RGB context may use the nearest retained frame within67ms. Geometry inputs
    remain exact; all original message stamps and bytes are preserved.
    """
    def __init__(self, *, retention_ns=8_000_000_000, memory_limit=256*1024*1024,
                 clock_ns=time.monotonic_ns):
        self.retention_ns,self.memory_limit=retention_ns,memory_limit
        self.rows=deque()
        self.bytes=0
        self.latest_ns=0
        self.lock=threading.Lock()
        self._clock_ns = clock_ns
        self._sequence = 0
        self._topic_stats = {}
        self._untracked_topics = 0
        self._evictions = deque(maxlen=64)
        # At most 64 exact missing keys can produce one late-arrival event each.
        self._missing_after_freeze = OrderedDict()

    def record_late_arrival(self, topic, stamp_ns):
        """Record an exact late callback, without retaining or substituting bytes."""
        with self.lock:
            pending = self._missing_after_freeze.pop((topic, stamp_ns), None)
            if pending is None:
                return
            folder, frozen_ns = pending
            event = dict(topic=topic, acquisition_stamp_ns=stamp_ns,
                         frozen_monotonic_ns=frozen_ns,
                         received_monotonic_ns=self._clock_ns(),
                         reason='EXACT_CALLBACK_AFTER_FREEZE', raw_exported=False)
            with (folder/'post_freeze.jsonl').open('a') as stream:
                stream.write(json.dumps(event)+'\n')

    def add(self, topic, ros_type, stamp_ns, raw):
        self.record_late_arrival(topic, stamp_ns)
        if stamp_ns<=0:return
        raw=bytes(raw)
        with self.lock:
            self._sequence += 1
            stats = self._topic_stats.get(topic)
            if stats is None and len(self._topic_stats) < 32:
                stats = dict(received=0, evicted_memory=0, evicted_time=0)
                self._topic_stats[topic] = stats
            if stats is not None:
                stats.update(received=stats['received']+1, last_stamp_ns=stamp_ns,
                             last_received_monotonic_ns=self._clock_ns(),
                             last_received_sequence=self._sequence)
            else:
                self._untracked_topics += 1
            self.latest_ns=max(self.latest_ns,stamp_ns)
            self.rows.append((topic,ros_type,stamp_ns,raw))
            self.bytes+=len(raw)
            while self.rows and (self.bytes>self.memory_limit
                    or self.rows[0][2]<self.latest_ns-self.retention_ns):
                reason = 'memory' if self.bytes > self.memory_limit else 'time'
                evicted = self.rows.popleft()
                self.bytes-=len(evicted[3])
                evicted_stats = self._topic_stats.get(evicted[0])
                if evicted_stats is not None:
                    evicted_stats['evicted_'+reason] += 1
                self._evictions.append(dict(topic=evicted[0], stamp_ns=evicted[2],
                                             reason=reason, sequence=self._sequence))

    def write(self, folder, stamp_ns, *, required_topics, history_ns=1_000_000_000):
        folder=Path(folder)
        folder.mkdir(parents=True,exist_ok=False)
        with self.lock:
            rows=[row for row in self.rows if stamp_ns-history_ns<=row[2]<=stamp_ns]
            # A later RGB may already have arrived at freeze. Include only the
            # chosen context outside the history, without waiting for callbacks.
            rgb = None
            if RGB_TOPIC in required_topics:
                candidates = [dict(topic=row[0], acquisition_stamp_ns=row[2], source=row)
                              for row in self.rows if row[0] == RGB_TOPIC]
                rgb = select_rgb_record(candidates, stamp_ns)
                if rgb is not None and rgb['acquisition_stamp_ns'] > stamp_ns:
                    rows.append(rgb['source'])
            frozen_ns = self._clock_ns()
            exact={topic for topic,_,stamp,_ in rows if stamp==stamp_ns}
            missing=sorted(set(required_topics)-exact)
            required_missing = [topic for topic in missing if topic != RGB_TOPIC or rgb is None]
            diagnostics = dict(frozen_monotonic_ns=frozen_ns, frozen_sequence=self._sequence,
                retained_bytes=self.bytes, memory_limit=self.memory_limit, retention_ns=self.retention_ns,
                topics={key:dict(value) for key,value in self._topic_stats.items()},
                untracked_topic_records=self._untracked_topics,
                recent_evictions=list(self._evictions),
                retained_rgb_stamps_ns=[row[2] for row in self.rows if row[0] == RGB_TOPIC],
                scope='receiver callbacks and eviction only; publisher/transport cause unknown')
            for topic in missing:
                self._missing_after_freeze[(topic,stamp_ns)] = (folder,frozen_ns)
                while len(self._missing_after_freeze)>64:
                    self._missing_after_freeze.popitem(last=False)
        records=[]
        for topic,kind,stamp,raw in rows:
            name=f'{len(records):04d}.cdr.gz'
            (folder/name).write_bytes(gzip.compress(raw,compresslevel=1,mtime=0))
            records.append(dict(file=name,topic=topic,ros_type=kind,acquisition_stamp_ns=stamp,
                raw_bytes=len(raw),sha256=hashlib.sha256(raw).hexdigest()))
        selected_rgb = select_rgb_record(records, stamp_ns) if RGB_TOPIC in required_topics else None
        result=dict(acquisition_stamp_ns=stamp_ns,history_ns=history_ns,records=records,
            required_topics=list(required_topics),
            rgb_association=rgb_association(selected_rgb, stamp_ns) if selected_rgb else None,
            missing_at_acquisition=missing,missing_required_inputs=required_missing,
            selected_acquisition_complete=not required_missing,
            capture_diagnostics=diagnostics,
            scope='Exact selected inputs plus recent window; older retained extrema not replayed')
        (folder/'manifest.json').write_text(json.dumps(result,indent=2)+'\n')
        return result
