"""Backpressure and cancellation on the continuous-mode evaluator."""
import threading
import time
from types import SimpleNamespace as NS

from luggage_perception.suction_work_queue import PreparedFrame, SuctionWorker


def frame(i):
    return PreparedFrame(NS(stamp_ns=i), None, {})


def test_latest_only_under_overload_and_shutdown():
    consumed, dropped, errors = [], [], []
    finished = threading.Event()

    def slow(job):
        time.sleep(.3)
        consumed.append(job.stamp_ns)
        if job.stamp_ns == 19:
            finished.set()

    worker = SuctionWorker(slow, errors.append, lambda f: dropped.append(f.stamp_ns),
                           lambda *args: False)
    try:
        for i in range(20):
            worker.submit(frame(i))
            time.sleep(.1)
        assert finished.wait(2)
    finally:
        assert worker.close()
    assert not errors and consumed[-1] == 19
    assert sorted(consumed + dropped) == list(range(20))
    assert dropped and consumed == sorted(consumed)


def test_cancel_pending_and_recover_after_evaluation_error():
    entered, resume, failed, done = [threading.Event() for _ in range(4)]
    dropped, results = [], []

    def evaluate(job):
        if job.stamp_ns == 1:
            entered.set()
            resume.wait(2)
            raise ValueError("bad frame")
        results.append(job.stamp_ns)
        done.set()

    worker = SuctionWorker(evaluate, lambda exc: failed.set(), dropped.append,
                           lambda *args: False)
    try:
        worker.submit(frame(1))
        assert entered.wait(2)
        worker.submit(frame(2))
        worker.clear()
        resume.set()
        assert failed.wait(2)
        worker.submit(frame(3))
        assert done.wait(2)
    finally:
        resume.set()
        assert worker.close()
    worker.submit(frame(4))
    assert results == [3]
    assert [x.stamp_ns for x in dropped] == [2, 4]


def test_old_epoch_or_replaced_instance_cannot_publish():
    from src.luggage_perception.scripts.luggage_detector_node import LuggageDetector
    from detector_fixture import detector_stub
    node = detector_stub(LuggageDetector, _camera=NS(epoch=2))
    node._use_semantic = node._box_epoch_seen = True
    node._box_id, node._box_generation = 'a', 1
    accepted = []
    for stamp, epoch, generation in [(1, 1, 1), (2, 2, 0), (3, 2, 1)]:
        inputs = NS(epoch=epoch, generation=generation, instance_id='a',
                    cloud=NS(header=NS(stamp=stamp)), session=0, config_digest="test")
        if node._current(inputs):
            accepted.append(stamp)
    assert accepted == [3]


def test_modes_have_only_one_evaluator_owner():
    import rclpy
    from src.luggage_perception.scripts.luggage_detector_node import LuggageDetector
    for mode in ('continuous', 'request', 'event'):
        rclpy.init(args=['--ros-args', '-p', 'use_semantic:=true',
                         '-p', 'top_surface_mode:=dynamic',
                         '-p', 'publish_box_top:=true', '-p', 'async_suction:=true',
                         '-p', 'pickup_mode:=' + mode])
        try:
            node = LuggageDetector()
            try:
                assert node._workers.suction is not None
            finally:
                node.destroy_node()
        finally:
            rclpy.shutdown()


def test_duplicate_and_late_inputs_do_not_replace_current_top():
    from src.luggage_perception.scripts.luggage_detector_node import LuggageDetector
    from luggage_msgs.msg import YoloDetections
    from detector_fixture import detector_stub
    submitted = []
    node = detector_stub(LuggageDetector, _use_semantic=False, _workers=NS(submit=submitted.append))
    for sec in [3, 3, 2, 4]:
        msg = YoloDetections()
        msg.header.stamp.sec = sec
        node._submit((msg, msg))
    assert [item.stamp_ns for item in submitted] == [3_000_000_000, 4_000_000_000]
