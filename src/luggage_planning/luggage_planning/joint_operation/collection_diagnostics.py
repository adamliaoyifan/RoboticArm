"""Opt-in bounded decision-boundary evidence; never a planning authority.

The environment selects a diagnostic destination only. Exhaustion/write failure
is reported in health and cannot change geometry, grants, ordering or adoption.
Run owners must reject a capture with incomplete health. No path/scene copies.
"""
import hashlib
import json
import os
from pathlib import Path
import resource
import time


_POSITION_EVENTS = frozenset({
    'decision_window', 'decision_dispatch', 'decision_failure',
    'work_dispatch', 'work_finish', 'certificate_decision', 'search_exit',
})


def diagnostic_roots():
    """Return the exclusive campaign or position journal destination."""
    campaign = os.environ.get('ELFIN_PLACEMENT_COLLECTION', '')
    positions = os.environ.get('ELFIN_POSITION_DECISIONS', '')
    if campaign and positions:
        raise ValueError('ELFIN_POSITION_DECISIONS conflicts with ELFIN_PLACEMENT_COLLECTION')
    return campaign, positions


class CollectionDiagnostics:
    def __init__(self, request_id, *, root=None, limit=64*1024*1024,
                 clock=time.monotonic_ns, cpu=time.process_time_ns):
        self.positions_only = False
        if root is None:
            campaign, positions = diagnostic_roots()
            root = campaign or positions
            self.positions_only = bool(positions)
        self.enabled=bool(root);self.request_id=request_id;self.limit=limit
        self.clock,self.cpu=clock,cpu;self.sequence=self.bytes=self.emit_ns=self.cpu_ns=0
        self.error='';self.stream=None;self.started=clock();self.closed=False
        self.frontier_versions={}
        self.events_hash = hashlib.sha256()
        self.object_bytes = 0
        self.domain_sha256 = None
        if self.enabled:
            try:
                self.folder=Path(root)/hashlib.sha256(request_id.encode()).hexdigest()
                self.folder.mkdir(parents=True,exist_ok=False)
                self.stream=(self.folder/'events.jsonl').open('xb',buffering=65536)
            except Exception as error:self.error=type(error).__name__+':'+str(error)

    def emit(self, event_type, **fields):
        if not self.enabled or self.error or self.closed:return
        if self.positions_only and event_type not in _POSITION_EVENTS:
            return
        began,processor=self.clock(),self.cpu()
        try:
            row=dict(schema='placement-collection-v1',event_seq=self.sequence+1,event_type=event_type,
                request_id=self.request_id,pid=os.getpid(),monotonic_ns=began,sim_ns=None,**fields)
            raw=(json.dumps(row,allow_nan=False,separators=(',',':'))+'\n').encode()
            size=len(raw)
            if self.bytes+self.object_bytes+size>self.limit:
                self.error='T1_BYTE_LIMIT';return
            self.stream.write(raw)
            if self.positions_only:
                self.stream.flush()
            self.bytes += size
            self.sequence += 1
            self.events_hash.update(raw)
        except Exception as error:self.error=type(error).__name__+':'+str(error)
        finally:
            self.emit_ns+=self.clock()-began;self.cpu_ns+=self.cpu()-processor

    def decision(self, source, native, window=None):
        """Freeze before policy calls. A lost diagnostic never changes dispatch."""
        if self.error or self.closed:
            return None
        began, processor = self.clock(), self.cpu()
        previous_emit, previous_cpu = self.emit_ns, self.cpu_ns
        try:
            from .admission_replay import AdmissionReplayStore
            from .decision_window import freeze_decision
            window, data = freeze_decision(source, native, window, self.request_id)
            if source.observed_domain is not None and self.domain_sha256 is None:
                store = AdmissionReplayStore(self.folder / 'objects', max_bytes=self.limit - self.bytes,
                                             request_id=self.request_id)
                self.domain_sha256 = store.put(source.observed_domain)
                self.object_bytes = store.bytes_written
            if window.observation.domain_sha256 != (self.domain_sha256 or ''):
                raise ValueError('DECISION_DOMAIN_MISMATCH')
            self.emit('decision_window', **data)
            return window
        except Exception as error:
            self.error = type(error).__name__ + ':' + str(error)
        finally:
            self.emit_ns = previous_emit + self.clock() - began
            self.cpu_ns = previous_cpu + self.cpu() - processor

    def dispatch(self, window, ranked, eligible, selected):
        if self.error or self.closed:
            return
        try:
            ids = {row.key: row.position_id for row in window.positions}
            policy_order = [ids[p.key] for p in ranked]
            ready = [ids[p.key] for p in eligible]
            dispatched = [ids[p.key] for p in selected]
            sent = set(dispatched)
            self.emit('decision_dispatch', batch_index=window.batch_index,
                policy_order=policy_order, eligible=ready, dispatched=dispatched,
                pending=[pid for pid in policy_order if pid not in sent])
        except Exception as error:
            self.error = type(error).__name__ + ':' + str(error)

    def budget(self,schedule,visit_end,requested,granted,work_id,stage,now):
        if not self.enabled or self.positions_only:return
        self.emit('budget',work_id=work_id,stage=stage,requested_s=requested,granted=granted,
            granted_s=requested if granted else 0.,global_remaining_s=max(0.,schedule.certification_deadline-now),
            layer_remaining_s=max(0.,schedule.active_deadline-now),visit_remaining_s=max(0.,visit_end-now),
            improvement_remaining_s=max(0.,schedule.improvement_deadline-now),
            certification_reserve_s=max(0.,schedule.certification_deadline-schedule.deadline),
            inflight_reserved_s=0.,used=dict(schedule.used),limits=dict(schedule.limits))

    def frontier(self,source,deferred,incumbent,reason):
        if not self.enabled or self.positions_only:return
        began,processor=self.clock(),self.cpu()
        previous_emit,previous_cpu=self.emit_ns,self.cpu_ns
        rows=[]
        for position in source.positions.values():
            row=dict(key=position.key,score=position.score,order=position.order,layer=position.layer,
                pending=position.key in source.pending,deferred=position.key in deferred,
                state='UNATTEMPTED' if not position.cursors else
                    'UNFINISHED' if any(not c.finished for c in position.cursors) else 'TERMINAL',
                work=[dict(candidate_id=c.candidate.candidate_id,finished=c.finished,progress=c.progress,
                    next_stage=getattr(c.current,'stage',None),required_s=getattr(c.current,'budget_s',None),
                    dependencies=sorted(c.dependencies)) for c in position.cursors])
            if row!=self.frontier_versions.get(position.order):
                self.frontier_versions[position.order]=row;rows.append(row)
        self.emit('frontier',reason=reason,positions=rows,encoding='delta_by_order',
            total_positions=len(source.positions),ungenerated_count=None,
            incumbent=list(incumbent.layout_score) if incumbent else None)
        # Include frontier materialization, not just JSON encoding/write.
        self.emit_ns=previous_emit+self.clock()-began
        self.cpu_ns=previous_cpu+self.cpu()-processor

    def close(self):
        if not self.enabled or self.closed:return
        self.closed=True
        if self.stream is None:
            return
        try:
            self.stream.close()
            elapsed=self.clock()-self.started
            health=dict(schema='placement-collection-health-v1',request_id=self.request_id,
                complete=not self.error,error=self.error,events=self.sequence,bytes=self.bytes,
                events_sha256=self.events_hash.hexdigest(),object_bytes=self.object_bytes,
                total_bytes=self.bytes+self.object_bytes,byte_limit=self.limit,emit_wall_ns=self.emit_ns,writer_cpu_ns=self.cpu_ns,
                request_wall_ns=elapsed,emit_fraction=self.emit_ns/elapsed if elapsed else None,
                writer_cpu_fraction=self.cpu_ns/elapsed if elapsed else None,
                process_peak_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
                rss_scope='process lifetime peak, not request heap or 1Hz series')
            (self.folder/'health.json').write_text(json.dumps(health,indent=2)+'\n')
        except Exception:
            # Missing health itself fails the external capture gate.
            pass
