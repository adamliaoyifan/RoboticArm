"""One budget owner for generation, independent certification and adoption.

Callbacks cannot authorize motion. A caller must bind `current` to the exact
model/scene/attachment/start/constraint identity of the certified incumbent.
"""
from dataclasses import dataclass
import math
import time


@dataclass(frozen=True)
class Improvement:
    trajectory: object | None
    certificate: object | None
    adopted: bool
    reason: str
    elapsed_s: float
    attempted: bool


class PostprocessBudget:
    def __init__(self, total_s, *, clock=time.monotonic):
        if not math.isfinite(total_s) or total_s <= 0:
            raise ValueError('positive postprocess budget required')
        self.remaining_s = float(total_s)
        self.clock = clock
        self.busy = False

    def improve(self, incumbent, certificate, *, original_duration_s,
                per_call_s, generation_s, deadline, cancelled, current,
                generate, certify, duration, generation_after_current=False):
        """Preserve incumbent on failure only while its complete input is current.

        generate(deadline) -> candidate; certify(candidate, deadline) -> certificate
        or None. Both callbacks must obey the passed absolute wall-clock deadline.
        A subprocess adapter enforces generation termination for native solvers.
        """
        if (certificate is None or not math.isfinite(original_duration_s)
                or original_duration_s <= 0 or not math.isfinite(per_call_s)
                or not math.isfinite(generation_s) or not 0 < generation_s < per_call_s):
            raise ValueError('certified incumbent and bounded profile required')
        if self.busy:
            raise RuntimeError('POSTPROCESS_ALREADY_RUNNING')
        began = self.clock()
        call_end = began + per_call_s
        attempted = False
        proposed_duration = None
        def live():
            return (not cancelled() and self.clock() < deadline and current()
                    and not cancelled() and self.clock() < deadline)
        def finish(reason, candidate=None, new_certificate=None):
            valid = live()
            elapsed = self.clock()-began
            if not valid:
                return Improvement(None,None,False,'INPUT_INVALID_OR_STOPPED',elapsed,attempted)
            if candidate is not None and (self.clock() >= call_end or proposed_duration+elapsed >= original_duration_s):
                reason = 'CERTIFICATION_DEADLINE' if self.clock() >= call_end else 'NO_NET_GAIN'
                candidate = new_certificate = None
            return Improvement(incumbent if candidate is None else candidate,
                certificate if new_certificate is None else new_certificate,
                candidate is not None,reason,elapsed,attempted)
        try:
            self.busy = True
            if not live():return finish('INPUT_INVALID_OR_STOPPED')
            # Never replace a full profile with repeated tiny calls.
            # Optional observation mode separates freshness from worker time,
            # but neither the shared allowance nor caller deadline is extended.
            worker_start = self.clock() if generation_after_current else began
            total_end = min(deadline, began + self.remaining_s)
            if total_end - worker_start < per_call_s:
                return finish('INSUFFICIENT_BUDGET')
            end = worker_start+per_call_s
            call_end = end
            attempted = True
            candidate = generate(worker_start+generation_s)
            if self.clock() >= worker_start+generation_s:return finish('GENERATION_DEADLINE')
            if not live():return finish('INPUT_INVALID_OR_STOPPED')
            if candidate is None:return finish('NO_CANDIDATE')
            proposed_duration = duration(candidate)
            if not math.isfinite(proposed_duration) or proposed_duration <= 0:
                return finish('INVALID_CANDIDATE_DURATION')
            if proposed_duration+self.clock()-began >= original_duration_s:
                return finish('NO_NET_GAIN')
            new_certificate = certify(candidate,min(end,deadline))
            if self.clock() >= end:return finish('CERTIFICATION_DEADLINE')
            if new_certificate is None:return finish('CERTIFICATION_REJECTED')
            if proposed_duration+self.clock()-began >= original_duration_s:
                return finish('NO_NET_GAIN')
            return finish('CERTIFIED_NET_IMPROVEMENT',candidate,new_certificate)
        except Exception as error:
            return finish('POSTPROCESS_ERROR:'+type(error).__name__+':'+str(error))
        finally:
            self.remaining_s = max(0.,self.remaining_s-(self.clock()-began))
            self.busy = False
