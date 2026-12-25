"""Planning pause boundaries and replay of observations pending acknowledgment."""
from contextlib import contextmanager


@contextmanager
def paused_for_planning(runtime,monitor=None):
    try:
        if monitor is None:runtime.set_physics_paused(True)
        else:runtime.set_physics_paused(True,monitor=monitor)
        yield
    finally:
        if monitor is None:runtime.set_physics_paused(False)
        else:runtime.set_physics_paused(False,monitor=monitor)


def verify_pause_record(record, observations, monitor):
    """Review every sample received during the wait, retaining the first failure."""
    failure = None
    for sample in observations:
        reason = monitor(sample)
        if reason and failure is None:
            failure = reason
    if not record['accepted']:
        raise RuntimeError('PLANNING_CLOCK_CONTROL_REJECTED')
    if failure:
        raise RuntimeError(failure)
