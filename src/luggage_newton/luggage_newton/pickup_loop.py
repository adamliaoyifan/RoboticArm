"""Serialize ROS callbacks independently of physics. Only the bridge owns the worker socket."""
from concurrent.futures import Future, ThreadPoolExecutor
from contextlib import contextmanager
from threading import Lock
import time


class StepBoundary:
    def __init__(self, commit, wake):
        self.commit = commit
        self.lock = Lock()
        self.pending = None
        self.wake = wake
        self.closed = False

    def close(self):
        with self.lock:
            self.closed = True
            if self.pending is not None:
                _, done = self.pending
                self.pending = None
                done.set_exception(RuntimeError("simulation closed during pickup transaction"))

    def submit(self, *args):
        with self.lock:
            if self.closed or self.pending is not None:
                raise RuntimeError("pickup transaction unavailable")
            done = Future()
            self.pending = args, done
            self.wake()
        return done.result()

    def dispatch(self):
        with self.lock:
            if self.pending is None:
                return
            args, done = self.pending
            self.pending = None
        try:
            refusal = self.commit(*args)
        except Exception as exc:
            done.set_exception(exc)
            raise
        done.set_result(refusal)


@contextmanager
def services(bridge, commit, cargo, ground_truth, output):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from luggage_msgs.srv import RemovePickupBoxV1
    from .pickup import PickupServices
    from .removal import RemovalService

    signal = bridge.create_guard_condition(lambda: None)
    boundary = StepBoundary(commit, signal.trigger)
    node = rclpy.create_node("newton_pickup")
    executor = SingleThreadedExecutor()

    def submit(operation, arrival, pending, removal=None):
        return boundary.submit(operation, arrival, pending, time.monotonic_ns(), removal)

    try:
        pickup = PickupServices(node, cargo, submit, ground_truth)
        removal = RemovalService(pickup, output)
        node.create_service(RemovePickupBoxV1, "/loading_cell/remove_pickup_box", removal.handle)
        executor.add_node(node)
        with ThreadPoolExecutor(max_workers=1) as pool:
            task = pool.submit(executor.spin)

            def dispatch():
                if task.done():
                    task.result()
                    raise RuntimeError("pickup executor stopped")
                boundary.dispatch()

            try:
                yield dispatch
            finally:
                boundary.close()
                executor.shutdown()
                task.result()
    finally:
        bridge.destroy_guard_condition(signal)
        node.destroy_node()
