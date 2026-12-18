from concurrent.futures import ThreadPoolExecutor

from threading import Event

import pytest

from luggage_newton.pickup_loop import StepBoundary


@pytest.mark.parametrize("fail", [True, False])
def test_only_dispatcher_touches_worker_and_waits_for_ack(fail):
    calls = []
    def commit(value):
        calls.append(value)
        if fail:
            raise ConnectionError("lost")
    signal = Event()
    boundary = StepBoundary(commit, signal.set)
    with ThreadPoolExecutor(max_workers=1) as pool:
        result = pool.submit(boundary.submit, 57)
        try:
            assert signal.wait(timeout=2)
            assert not result.done() and not calls
            if fail:
                with pytest.raises(ConnectionError):
                    boundary.dispatch()
                with pytest.raises(ConnectionError):
                    result.result(timeout=1)
            else:
                boundary.dispatch()
                assert result.result(timeout=1) is None
            assert calls == [57]
        finally:
            boundary.close()


def test_closed_bridge_cannot_confirm_pending_mutation():
    signal = Event()
    boundary = StepBoundary(lambda: pytest.fail("mutation"), signal.set)
    with ThreadPoolExecutor(max_workers=1) as pool:
        result = pool.submit(boundary.submit)
        ready = signal.wait(timeout=2)
        boundary.close()
        assert ready
        with pytest.raises(RuntimeError):
            result.result(timeout=1)
        with pytest.raises(RuntimeError):
            boundary.submit()
