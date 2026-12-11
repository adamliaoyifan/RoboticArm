"""Bounded latest-frame retries with injected acquisition and evaluation ports."""
from dataclasses import dataclass


@dataclass(frozen=True)
class WindowSelection:
    detected: object
    confidence: float
    stamp: object
    reason: str
    attempt: int


def select_latest(*, latest, evaluate, wait_newer, retryable, retries, period):
    previous_stamp = None
    selected_stamp = None
    detected, confidence = None, 0.0
    reason = 'DETECT_NO_CLOUD'
    for attempt in range(1 + int(retries)):
        hit = latest()
        if hit is None:
            selected_stamp = None
            reason = 'DETECT_NO_CLOUD'
        else:
            previous_stamp, frame = hit
            selected_stamp = float(previous_stamp)
            detected, confidence, reason = evaluate(frame, selected_stamp)
            if detected is not None:
                return WindowSelection(detected, confidence, selected_stamp, reason, attempt)
        if attempt >= retries or not retryable(reason):
            break
        wait_newer(previous_stamp, period)
    return WindowSelection(detected, confidence, selected_stamp, reason, attempt)
