"""Preparation watchdog policy and additive diagnostic stage timing.

The default is a configurable diagnostic watchdog, not a production latency
target. The request still sets one absolute deadline. Timings are nested scopes;
their durations must not be summed to infer total request time.
"""
from dataclasses import dataclass
import math
import time

from luggage_description.operation_timing import (
    execution_observation_age_limit_ns, validate_preparation_budget,
)


DEFAULT_MAX_PREPARATION_BUDGET_S = 300.
CPP_PREPARE_LIMIT_S = 10.
DEFAULT_VELOCITY_SCALE = .2
DEFAULT_ACCELERATION_SCALE = .1
DEFAULT_PREPARATION_EVIDENCE_BYTES = 256 * 1024 * 1024
# A search must not consume the space needed to record its terminal response.
PREPARATION_TERMINAL_EVIDENCE_BYTES = 16 * 1024 * 1024


@dataclass(frozen=True)
class PreparationBudget:
    max_budget_s: float = DEFAULT_MAX_PREPARATION_BUDGET_S

    def __post_init__(self):
        validate_preparation_budget(self.max_budget_s)

    def admits(self, requested_s):
        return (not isinstance(requested_s, bool) and math.isfinite(requested_s)
                and 0 < requested_s <= self.max_budget_s)

    @property
    def evidence_byte_limit(self):
        """Stored CDR allowance per request, scaled with the owner watchdog.

        Retain the normal 256 MiB allowance for budgets up to 300 seconds.
        Extended exploration retains the same bytes-per-second allowance;
        the campaign's independent disk cap still bounds the whole run.
        """
        scale = max(1., self.max_budget_s / DEFAULT_MAX_PREPARATION_BUDGET_S)
        return math.ceil(DEFAULT_PREPARATION_EVIDENCE_BYTES * scale)


class StageTimings:
    """Append one bounded diagnostic per attempted boundary, including errors."""

    def __init__(self, scope, trace, *, clock=time.monotonic, unit=None,
                 thread_clock=time.thread_time, process_clock=time.process_time):
        self.scope, self.trace, self.clock, self.unit = scope, trace, clock, unit
        self.thread_clock, self.process_clock = thread_clock, process_clock

    def call(self, stage, function, *args, **kwargs):
        began = self.clock()
        thread_began, process_began = self.thread_clock(), self.process_clock()
        outcome = 'completed'
        try:
            return function(*args, **kwargs)
        except BaseException:
            outcome = 'error'
            raise
        finally:
            ended = self.clock()
            thread_ended, process_ended = self.thread_clock(), self.process_clock()
            row = ('timing', self.scope, stage, max(0., ended-began), outcome)
            self.trace.append(row if self.unit is None else row+(self.unit,))
            # Preserve the duration row's wire shape. Absolute intervals let
            # evidence consumers union nested/concurrent work on this host;
            # adding durations would count the same preparation work twice.
            self.trace.append(('timing_interval', self.scope, stage, began,
                               ended, outcome, self.unit))
            self.trace.append(('timing_cpu', self.scope, stage, began, ended,
                               max(0., thread_ended-thread_began),
                               max(0., process_ended-process_began), outcome, self.unit))
