"""One request owns shared witnesses, attempts, consumers and resource limits.

No map is copied or mutated. A result reference never grants execution. Work
completion and witness validity are separate, and all late results are refused.
"""
from .tracked_memory import TrackedDict, TrackedList, TrackedOrderedDict, TrackedSet

from collections import Counter, OrderedDict
from concurrent.futures import Future
from dataclasses import dataclass, replace
import threading
import time

from luggage_planning.joint_operation.search_keys import input_key, RequestInputKeys
from luggage_planning.joint_operation.search_schedule import pose_key
from luggage_planning.joint_operation.search_types import (
    CertifiedIncumbent, PlacementProposal, ResultState, SearchContext, WorkResult,
)


from luggage_planning.joint_operation.memory_accounting import (
    retained_size, AccountingDiagnostics,
)

from luggage_planning.joint_operation.incremental_memory import IncrementalMemory
from .trace_store import TraceStore


@dataclass(frozen=True)
class WorkOutcome:
    state: ResultState
    payload: object = None
    complete: bool = False
    rejection_scope: tuple = ()
    reason: str = ''
    source_refs: tuple = ()
    backend_calls: int = 1
    producer_request_id: str = ''

    def __post_init__(self):
        object.__setattr__(self, 'state', ResultState(self.state))
        if (type(self.complete) is not bool or type(self.backend_calls) is not int
                or self.backend_calls < 0 or self.state is ResultState.VALID and self.payload is None
                or self.state is ResultState.REJECTED and (not self.rejection_scope or not self.reason)):
            raise ValueError('INVALID_WORK_OUTCOME')


@dataclass(frozen=True)
class WorkTicket:
    attempt_key: str
    future: Future
    owner: bool
    result_id: str


class SearchSession:
    default_memory_mode = "legacy"
    def __init__(self, context, *, max_bytes=1024*1024*1024, clock=time.monotonic,
                 cancelled=lambda: False, trace=None, content_reuse=False, memory_mode=None,
                 identity_reuse=False):
        if type(context) is not SearchContext or type(max_bytes) is not int or max_bytes < 1:
            raise ValueError('TYPED_CONTEXT_AND_POSITIVE_RESOURCE_LIMIT_REQUIRED')
        self.context, self.max_bytes, self.clock, self.cancelled = context, max_bytes, clock, cancelled
        self.context_key = input_key('search-context-v1', context)
        self.trace = trace if trace is not None else TraceStore()
        self.lock = threading.RLock()
        self.results, self.attempts, self.running = TrackedOrderedDict(), TrackedDict(), TrackedDict()
        self.valid, self.consumers, self.scenes, self.proposals = (TrackedDict() for _ in range(4))
        self.active_consumers = TrackedDict()
        self.pinned, self.incumbent = TrackedSet(), None
        self.protected = TrackedSet()
        self.retained_state = TrackedDict()
        from .frozen_scene import current_entries
        self.retained_state["frozen_scenes"] = current_entries()
        from .frontier_inputs import current_entries as frontier_entries
        self.retained_state["frontier_inputs"] = frontier_entries()
        self.invalid_reason, self.resource_reason = '', ''
        self.counts, self.backend_s = Counter(), Counter()
        self.counter = 0
        self.peak_bytes = 0
        self.accounting = AccountingDiagnostics()
        self.memory_mode = memory_mode or self.default_memory_mode
        if self.memory_mode not in ('legacy', 'shadow', 'event'):
            raise ValueError('UNKNOWN_MEMORY_ACCOUNTING_MODE')
        from .event_memory import EventMemory
        self.memory = EventMemory() if self.memory_mode == 'event' else IncrementalMemory()
        self.shadow_memory = EventMemory() if self.memory_mode == 'shadow' else None
        self.shadow_checks = 0
        self.input_keys = RequestInputKeys(content_reuse=content_reuse, identity_reuse=identity_reuse)
        self.retained_state["input_keys"] = (self.input_keys.snapshots, self.input_keys.records,
                                              self.input_keys.scene_contents, self.input_keys.scene_text.objects, self.input_keys.scene_timing, self.input_keys.record_sweep)

    def _live(self):
        if self.invalid_reason:
            return False
        if self.cancelled() or self.clock() >= self.context.deadline:
            self.invalidate('CANCELLED' if self.cancelled() else 'GLOBAL_DEADLINE')
            return False
        return True

    def _memory_roots(self):
        # Fixed diagnostic metadata is included; samples also belong to trace.
        return tuple((name, getattr(self, name)) for name in (
            'context', 'results', 'attempts', 'running', 'valid', 'consumers',
            'scenes', 'proposals', 'active_consumers', 'pinned', 'protected',
            'incumbent', 'trace', 'retained_state')) + (('accounting', self.accounting.data),)

    @property
    def memory_bytes(self):
        return self._measure_memory("inspection")

    def _measure_memory(self, reason):
        self.input_keys.prune_dead_records()
        scan = (self.memory.measure(self._memory_roots(), detailed=reason == 'record')
                if self.memory_mode == 'event' else self.memory.measure(self._memory_roots()))
        if self.shadow_memory is not None:
            shadow = self.shadow_memory.measure(self._memory_roots())
            self.shadow_checks += 1
            if shadow['payload_bytes'] != scan['payload_bytes']:
                raise RuntimeError('MEMORY_SHADOW_MISMATCH:'+str((reason,
                    scan['payload_bytes'], shadow['payload_bytes'])))

        self.accounting.observe(scan, reason, self.trace, dict(
            results=len(self.results), attempts=len(self.attempts), scenes=len(self.scenes),
            proposals=len(self.proposals), trace_rows=len(self.trace),
            consumers=sum(len(value) for value in self.consumers.values())))
        return scan['bytes']

    def enforce_limit(self):
        with self.lock:
            return self._fit("scheduler")

    def _fit(self, reason="mutation"):
        # The graph is unchanged between the peak and capacity decisions.
        # Snapshot it once; rescan only after an eviction changes ownership.
        retained_bytes = self._measure_memory(reason)
        self.peak_bytes = max(self.peak_bytes, retained_bytes)
        while retained_bytes > self.max_bytes:
            victim = next((key for key in self.results if key not in self.pinned and key not in self.protected
                           and not self.active_consumers.get(key)), None)
            if victim is None:
                self.resource_reason = 'SESSION_RESOURCE_LIMIT'
                return False
            result = self.results.pop(victim)
            if self.valid.get(result.witness_key) == victim:
                del self.valid[result.witness_key]
            # Keep small attempt tombstones: eviction is never evidence of
            # infeasibility and cannot silently restart the same attempt.
            self.counts['evicted_results'] += 1
            retained_bytes = self._measure_memory(reason)
        return True

    def _empty(self, witness_key, attempt_key, producer_id, reason, state=ResultState.INCOMPLETE):
        self.counter += 1
        return WorkResult('result-'+str(self.counter), witness_key, attempt_key, state, None,
                          False, (), reason, 0., producer_id, ())

    def begin(self, kind, witness_key, attempt_key, *, consumer, producer_id, reuse_valid=True):
        with self.lock:
            if not all((kind, witness_key, attempt_key, consumer, producer_id)):
                raise ValueError('COMPLETE_WORK_IDENTITY_REQUIRED')
            self.counts['consumers'] += 1
            if not self._live() or self.resource_reason:
                result = self._empty(witness_key, attempt_key, producer_id,
                    self.invalid_reason or self.resource_reason,
                    ResultState.INVALIDATED if self.invalid_reason else ResultState.INCOMPLETE)
                future = Future(); future.set_result(result)
                return WorkTicket(attempt_key, future, False, result.result_id)
            result_id = self.valid.get(witness_key) if reuse_valid else None
            if result_id in self.results:
                result = self.results[result_id]
                self.results.move_to_end(result_id)
                self.consumers.setdefault(result_id, TrackedSet()).add(consumer)
                self.active_consumers.setdefault(result_id, TrackedSet()).add(consumer)
                self.counts['valid_hits'] += 1
                self.trace.append(('shared_valid', result_id, result.producer_request_id, consumer, witness_key))
                if not self._fit("valid_hit"):
                    result = self._empty(witness_key, attempt_key, result.producer_request_id, self.resource_reason)
                future = Future(); future.set_result(result)
                return WorkTicket(attempt_key, future, False, result.result_id)
            if attempt_key in self.running:
                row = self.running[attempt_key]
                self.consumers[row['result_id']].add(consumer)
                self.active_consumers[row['result_id']].add(consumer)
                self.counts['inflight_hits'] += 1
                self.trace.append(('shared_running', row['result_id'], row['producer_id'], consumer, witness_key))
                self._fit("inflight_hit")
                return WorkTicket(attempt_key, row['future'], False, row['result_id'])
            if attempt_key in self.attempts:
                result_id, original_producer = self.attempts[attempt_key]
                result = self.results.get(result_id) or self._empty(witness_key, attempt_key,
                    original_producer, 'EVICTED_ATTEMPT_REQUIRES_NEW_ALLOCATION')
                self.counts['repeat_attempts_suppressed'] += 1
                self.trace.append(('shared_attempt', result_id, consumer, result.state.value, result.reason))
                # Attempt tombstones and consumer provenance also consume the
                # request budget, even when no backend work is submitted.
                if not self._fit("repeat_attempt"):
                    result = self._empty(witness_key, attempt_key, original_producer, self.resource_reason)
                future = Future(); future.set_result(result)
                return WorkTicket(attempt_key, future, False, result.result_id)
            self.counter += 1
            result_id = 'result-'+str(self.counter)
            future = Future()
            self.consumers[result_id] = TrackedSet((consumer,))
            self.active_consumers[result_id] = TrackedSet((consumer,))
            self.running[attempt_key] = TrackedDict(kind=kind, witness_key=witness_key, producer_id=producer_id,
                result_id=result_id, began=self.clock(), future=future, submitted=False)
            self.trace.append(('work_registered', kind, result_id, witness_key, attempt_key, consumer))
            if not self._fit("register"):
                self.running.pop(attempt_key)
                result = self._empty(witness_key, attempt_key, producer_id, self.resource_reason)
                future.set_result(result)
                return WorkTicket(attempt_key, future, False, result.result_id)
            return WorkTicket(attempt_key, future, True, result_id)

    def execute(self, ticket, producer):
        if not ticket.owner:
            return ticket.future
        with self.lock:
            row = self.running.get(ticket.attempt_key)
            if row is None or row['future'] is not ticket.future or row['submitted']:
                raise ValueError('WORK_TICKET_ALREADY_SUBMITTED_OR_FOREIGN')
            row['submitted'] = True
            live = self._live() and not self.resource_reason
            if live:
                self.counts['backend_invocations'] += 1
        began = self.clock()
        try:
            outcome = producer() if live else WorkOutcome(
                ResultState.INVALIDATED if self.invalid_reason else ResultState.INCOMPLETE,
                reason=self.invalid_reason or self.resource_reason, backend_calls=0)
            if type(outcome) is not WorkOutcome:
                raise ValueError('TYPED_WORK_OUTCOME_REQUIRED')
        except Exception as error:
            outcome = WorkOutcome(ResultState.INCOMPLETE,
                reason='BACKEND_ERROR:'+type(error).__name__+':'+str(error), backend_calls=0)
            with self.lock:
                self.counts['unclassified_backend_errors'] += 1
        elapsed = max(0., self.clock()-began)
        with self.lock:
            self.running.pop(ticket.attempt_key, None)
            self.backend_s[row['kind']] += elapsed
            self.counts['actual_calls'] += outcome.backend_calls
            self.counts[row['kind']+'_calls'] += outcome.backend_calls
            if not self._live():
                outcome = WorkOutcome(ResultState.INVALIDATED, reason=self.invalid_reason,
                                      source_refs=outcome.source_refs)
            result = WorkResult(row['result_id'], row['witness_key'], ticket.attempt_key,
                outcome.state, outcome.payload, outcome.complete, outcome.rejection_scope,
                outcome.reason, elapsed, outcome.producer_request_id or row['producer_id'], outcome.source_refs)
            self.results[result.result_id] = result
            self.attempts[ticket.attempt_key] = (result.result_id, result.producer_request_id)
            if result.state is ResultState.VALID:
                self.valid[result.witness_key] = result.result_id
            self.trace.append(('work_result', result.result_id, row['kind'], result.state.value,
                result.reason, result.search_complete, result.rejection_scope, elapsed, result.producer_request_id))
            fits = self._fit("result")
            # A result evicted at insertion cannot escape the resource boundary.
            if not fits or result.result_id not in self.results:
                self.results.pop(result.result_id, None)
                self.valid.pop(result.witness_key, None)
                result = replace(result, state=ResultState.INCOMPLETE, payload=None,
                                 search_complete=False, rejection_scope=(), reason='SESSION_RESOURCE_LIMIT')
                self.resource_reason = 'SESSION_RESOURCE_LIMIT'
            ticket.future.set_result(result)
            return ticket.future

    def run(self, kind, witness_key, attempt_key, *, consumer, producer_id, producer, reuse_valid=True):
        ticket = self.begin(kind, witness_key, attempt_key, consumer=consumer,
                            producer_id=producer_id, reuse_valid=reuse_valid)
        return self.execute(ticket, producer).result()

    def intern_scene(self, snapshot):
        with self.lock:
            if not self._live() or self.resource_reason:
                raise RuntimeError(self.invalid_reason or self.resource_reason)
            key = self.input_keys.scene(snapshot)
            if key not in self.scenes:
                self.scenes[key] = snapshot
                if not self._fit():
                    del self.scenes[key]
                    raise RuntimeError(self.resource_reason)
            else:
                self.counts['scene_hits'] += 1
            return self.scenes[key]

    def register_proposal(self, proposal):
        if type(proposal) is not PlacementProposal:
            raise ValueError('TYPED_PLACEMENT_PROPOSAL_REQUIRED')
        key = input_key('placement', pose_key(proposal.container_from_settled_box), proposal.orientation_id,
                        proposal.support_identity)
        with self.lock:
            prior = self.proposals.get(key)
            self.proposals[key] = proposal if prior is None else replace(prior, sources=prior.sources | proposal.sources)
            if not self._fit():
                raise RuntimeError(self.resource_reason)
            return self.proposals[key]

    def retain_incumbent(self, incumbent):
        if type(incumbent) is not CertifiedIncumbent:
            raise ValueError('TYPED_CERTIFIED_INCUMBENT_REQUIRED')
        with self.lock:
            if not self._live() or incumbent.plan.identity != self.context.identity:
                return False
            if any(ref not in self.results or self.results[ref].state is not ResultState.VALID
                   for ref in incumbent.dependency_refs):
                raise ValueError('INCUMBENT_DEPENDENCY_UNAVAILABLE')
            self.incumbent = incumbent
            self.pinned = TrackedSet(incumbent.dependency_refs)
            self._fit()
            return True

    def release(self, consumer):
        """Caller has stopped holding these result payloads; provenance remains."""
        with self.lock:
            for consumers in self.active_consumers.values():
                consumers.discard(consumer)

    def invalidate(self, reason):
        with self.lock:
            if not self.invalid_reason:
                self.invalid_reason = reason
                self.valid.clear()
                self.trace.append(('session_invalidated', reason))

    def finish(self):
        self.invalidate('SESSION_ENDED')

    def record(self):
        with self.lock:
            retained_bytes = self._measure_memory("record")
            self.peak_bytes = max(self.peak_bytes, retained_bytes)
            return dict(schema='request-search-session-v1', memory_mode=self.memory_mode,
                shadow_checks=self.shadow_checks,
                input_key_timing=dict(self.input_keys.scene_timing, scene_decodes=self.input_keys.scene_decodes,
                    identity_hits=self.input_keys.scene_hits, subtree_hits=self.input_keys.scene_text.hits), accounting=self.accounting.data, counts=dict(self.counts),
                backend_s=dict(self.backend_s), retained_bytes=retained_bytes, peak_bytes=self.peak_bytes,
                max_bytes=self.max_bytes, resource_reason=self.resource_reason,
                invalid_reason=self.invalid_reason, retained_results=len(self.results),
                running=len(self.running), attempts=len(self.attempts),
                saved_calls=self.counts['valid_hits']+self.counts['inflight_hits'],
                consumers={key: sorted(value) for key, value in self.consumers.items()})
