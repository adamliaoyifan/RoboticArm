"""Ordered shutdown for standalone ROS perception executables only."""
from contextlib import contextmanager
import signal

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions


@contextmanager
def perception_runtime(argv):
    """Drain callbacks and destroy the node while its publishers are still valid.

    Humble's default SIGINT handler shuts down the context immediately, even
    during inference. Only request a stop here. Never take locks in a handler.
    """
    stopping = False

    def request_stop(signum, frame):
        nonlocal stopping
        stopping = True

    def spin(node, executor):
        executor.add_node(node)
        try:
            while not stopping and rclpy.ok():
                executor.spin_once(timeout_sec=0.1)
        except ExternalShutdownException:
            pass
        finally:
            executor.shutdown()

    previous = {sig: signal.signal(sig, request_stop)
                for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        rclpy.init(args=argv, signal_handler_options=SignalHandlerOptions.NO)
        try:
            yield spin
        finally:
            rclpy.try_shutdown()
    finally:
        for sig, handler in previous.items():
            signal.signal(sig, handler)
