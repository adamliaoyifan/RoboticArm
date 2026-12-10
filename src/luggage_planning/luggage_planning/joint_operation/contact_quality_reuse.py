"""Request-local quality reuse only for an immutable retained observation.

A live service may change samples/policy; its results are never reused here.
The original receipt/query IDs survive hits. The trace names new consumers,
so cached evidence is not reported as a newly issued RPC.
"""
import math
from rclpy.serialization import serialize_message
from .contacts import ContactBatchEvidence, contact_query
from .search_keys import input_key
from .tracked_memory import TrackedOrderedDict


class ContactQualityReuse:
    def __init__(self, native, *, clock, trace, capacity=512):
        self.native, self.clock, self.trace = native, clock, trace
        self.capacity = capacity
        self.entries = TrackedOrderedDict()
        self.calls = self.hits = self.evictions = 0

    def evaluate(self, domain, detection, queries, model, *, deadline, cancelled,
                 retained_observation=None, max_refinements=3, expected_policy_sha256=''):
        options = dict(deadline=deadline, cancelled=cancelled,
            retained_observation=retained_observation, max_refinements=max_refinements,
            expected_policy_sha256=expected_policy_sha256)
        if not math.isfinite(deadline):
            return ContactBatchEvidence(False, 'INVALID_CONTACT_QUALITY_DEADLINE')
        if cancelled() or self.clock() >= deadline:
            return ContactBatchEvidence(False, 'CANCELLED_OR_DEADLINE')
        if retained_observation is None:
            self.calls += 1
            return self.native.evaluate(domain, detection, queries, model, **options)
        from .actual_contact import RetainedContactObservation
        if type(retained_observation) is not RetainedContactObservation:
            return ContactBatchEvidence(False, 'INVALID_CONTACT_QUALITY_INPUT:FROZEN_DIRECTED_OBSERVATION_MISMATCH')
        binding = retained_observation.binding
        if (retained_observation.domain != domain or binding.domain_sha256 != domain.digest()
                or expected_policy_sha256 and expected_policy_sha256 != binding.quality_policy_sha256):
            return ContactBatchEvidence(False, 'INVALID_CONTACT_QUALITY_INPUT:FROZEN_DIRECTED_OBSERVATION_MISMATCH')
        try:
            # Preserve the original validation before any lookup. IDs identify
            # consumers, not geometric quality; only numeric queries are shared.
            request = contact_query(domain, detection, queries, model, budget_s=min(10., deadline-self.clock()),
                max_refinements=max_refinements, expected_policy_sha256=binding.quality_policy_sha256)
            key = input_key('frozen-contact-quality-v1', binding, bytes(serialize_message(request.detection)),
                model.as_dict(), max_refinements,
                tuple((tuple(q.center_uv_top_m), q.yaw_rad) for q in queries))
        except (ValueError, TypeError):
            self.calls += 1
            return self.native.evaluate(domain, detection, queries, model, **options)
        if cancelled() or self.clock() >= deadline:
            return ContactBatchEvidence(False, 'CANCELLED_OR_DEADLINE')
        old = self.entries.get(key)
        if old is not None:
            self.hits += 1
            self.entries.move_to_end(key)
            self.trace.append(('contact_quality_shared', key,
                tuple(v[0] for v in old.verdicts), tuple(q.query_id for q in queries)))
            return old
        self.calls += 1
        result = self.native.evaluate(domain, detection, queries, model, **options)
        if cancelled() or self.clock() >= deadline:
            return ContactBatchEvidence(False, 'CANCELLED_OR_DEADLINE')
        if result.complete:
            self.entries[key] = result
            while len(self.entries) > self.capacity:
                self.entries.popitem(last=False)
                self.evictions += 1
        return result

    def stats(self):
        return dict(actual_calls=self.calls, reused_batches=self.hits, entries=len(self.entries), evictions=self.evictions, capacity=self.capacity)
