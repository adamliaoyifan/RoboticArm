"""Bounded diagnostics for request memory accounting, not process RSS.

Attribution follows root order: shared objects belong to the first root visited.
The traversal preserves the resource check's original Python-object semantics.
"""
from .tracked_memory import TrackedDict
from .trace_store import append_snapshot

from collections import deque
from dataclasses import fields, is_dataclass
import sys
import time
from .immutable_joint_path import ImmutableJointPath


def _visitor(seen):
    def visit(value):
        if id(value) in seen:
            return 0
        seen.add(id(value))
        size = sys.getsizeof(value)
        if type(value) is ImmutableJointPath:
            size += visit(value.buffer)
        elif is_dataclass(value):
            if hasattr(value, '__dict__'):
                size += sys.getsizeof(value.__dict__)
            size += sum(visit(getattr(value, field.name)) for field in fields(value))
        elif isinstance(value, dict):
            size += sum(visit(k)+visit(v) for k, v in value.items())
        elif isinstance(value, (tuple, list, set, frozenset, deque)):
            size += sum(visit(item) for item in value)
        return size
    return visit


def retained_size(values):
    return _visitor(set())(values)


def measure_roots(roots):
    """One traversal; preserve outer-tuple size and cross-root deduplication."""
    values = tuple(value for _, value in roots)
    seen = {id(values)}
    visit = _visitor(seen)
    total = sys.getsizeof(values)
    rows = {}
    began, cpu = time.perf_counter(), time.thread_time()
    for name, value in roots:
        before = len(seen)
        started, cpu_started = time.perf_counter(), time.thread_time()
        size = visit(value)
        rows[name] = dict(bytes=size, objects=len(seen)-before,
                          wall_s=time.perf_counter()-started,
                          thread_cpu_s=time.thread_time()-cpu_started)
        total += size
    return dict(bytes=total, objects=len(seen), roots=rows,
                wall_s=time.perf_counter()-began, thread_cpu_s=time.thread_time()-cpu)


class AccountingDiagnostics:
    """Fixed-size aggregate plus at most 32 trace samples per request."""
    MAX_SAMPLES = 32

    def __init__(self):
        self.data = TrackedDict(scans=0, wall_s=0., thread_cpu_s=0., max_scan_s=0.,
                         samples=0, by_reason=TrackedDict(), latest=TrackedDict())

    def observe(self, scan, reason, trace, counts):
        data = self.data
        data['scans'] += 1
        data['wall_s'] += scan['wall_s']
        data['thread_cpu_s'] += scan['thread_cpu_s']
        data['max_scan_s'] = max(data['max_scan_s'], scan['wall_s'])
        reason_row = data['by_reason'].setdefault(reason, TrackedDict(scans=0, wall_s=0., thread_cpu_s=0.))
        reason_row['scans'] += 1
        reason_row['wall_s'] += scan['wall_s']
        reason_row['thread_cpu_s'] += scan['thread_cpu_s']
        data['latest'] = scan
        number = data['scans']
        # Compact intervals cover every scan; detailed root payloads stay sampled.
        # These rows remain charged to the existing request trace resource cap.
        if 't_start' in scan:
            trace.append(('accounting_interval', number, reason, scan['t_start'],
                          scan['t_end'], scan['thread_cpu_s'], scan['process_cpu_s']))
        if data['samples'] < self.MAX_SAMPLES and (number == 1 or number % 128 == 0):
            data['samples'] += 1
            append_snapshot(trace, ('resource_accounting', number, reason, dict(counts), scan))
