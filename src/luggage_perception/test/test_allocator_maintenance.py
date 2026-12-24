from types import SimpleNamespace as NS
import importlib.util
from pathlib import Path
import pytest

from luggage_perception.allocator_maintenance import start_malloc_trim_timer


def test_optional_trim_runs_at_interval_and_returns_stop_handle(monkeypatch):
    import ctypes
    import threading
    calls = []
    class Trim:
        def __call__(self, value):
            calls.append(value)
    trim = Trim()
    waits = iter([False, True])
    stop = NS(wait=lambda interval: next(waits))
    monkeypatch.setattr(ctypes, 'CDLL', lambda name: NS(malloc_trim=trim))
    monkeypatch.setattr(threading, 'Event', lambda: stop)
    monkeypatch.setattr(threading, 'Thread', lambda target, daemon: NS(start=target))
    assert start_malloc_trim_timer(.01) is stop
    assert calls == [0]
    assert trim.argtypes == [ctypes.c_size_t]


def test_missing_allocator_support_is_optional(monkeypatch):
    import ctypes
    def missing(name):
        raise OSError('no libc')
    monkeypatch.setattr(ctypes, 'CDLL', missing)
    assert start_malloc_trim_timer() is None


@pytest.mark.parametrize('filename,node_class', [
    ('semantic_point_filter_node.py', 'SemanticPointFilterNode'),
    ('sensor_preprocessor_node.py', 'SensorPreprocessorNode'),
])
def test_node_entry_starts_shared_timer_with_default_interval(monkeypatch, filename, node_class):
    import ctypes
    import threading
    source = Path(__file__).resolve().parents[1] / 'scripts' / filename
    spec = importlib.util.spec_from_file_location('allocator_entry_fixture', source)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    waits = []
    class Trim:
        def __call__(self, value):
            pass
    stop = NS(wait=lambda interval: waits.append(interval) or True, set=lambda: None)
    monkeypatch.setattr(ctypes, 'CDLL', lambda name: NS(malloc_trim=Trim()))
    monkeypatch.setattr(threading, 'Event', lambda: stop)
    def thread(target, daemon):
        # Run the allocator entry, but not the unrelated publisher loop.
        return NS(start=target if target.__name__ == '_tick' else lambda: None,
                  join=lambda **kwargs: None)
    monkeypatch.setattr(threading, 'Thread', thread)
    node = NS(destroy_node=lambda: None, shutdown_tf=lambda: None)
    monkeypatch.setattr(module, node_class, lambda: node)
    monkeypatch.setattr(module.rclpy, 'init', lambda **kwargs: None)
    monkeypatch.setattr(module.rclpy, 'shutdown', lambda: None)
    monkeypatch.setattr(module.rclpy, 'try_shutdown', lambda: None)
    monkeypatch.setattr(module.rclpy, 'spin', lambda node: None)
    running = iter([True, False])
    monkeypatch.setattr(module.rclpy, 'ok', lambda: next(running))
    events = []
    if hasattr(module, 'MultiThreadedExecutor'):
        monkeypatch.setattr(module, 'MultiThreadedExecutor', lambda **kwargs:
            NS(add_node=events.append, spin_once=lambda timeout_sec: events.append('spin'),
               shutdown=lambda: events.append('shutdown')))
    module.main()
    assert waits == [10.0]
    assert node._trim_stop is stop
    if node_class == 'SemanticPointFilterNode':
        assert events == [node, 'spin', 'shutdown']
