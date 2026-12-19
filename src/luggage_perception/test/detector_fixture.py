"""A detector with real capture/session state and no ROS entities for boundary tests."""
from types import SimpleNamespace
import threading

from luggage_perception.detector_acquisition import AcquisitionBuffer


def detector_stub(cls, **kwargs):
    node = cls.__new__(cls)
    node._frame_lock = threading.RLock()
    node._view_lock = threading.Lock()
    node._session = 0
    node._camera = SimpleNamespace(epoch=0, observe=lambda *args: False)
    node._inputs = AcquisitionBuffer(10, 16, .25)
    node._config_digest = "test"
    node._stopping = False
    node._use_instance_mask = True
    node._stamp_age_sec = lambda stamp: 0.
    node._cloud_max_age = 1.
    node._workers = SimpleNamespace(clear=lambda: None)
    node._observations = node._preview = node._pickup_evidence = None
    node._directed_suction_service = node._declared_size = None
    node._auth_reads = []
    node._status = {}
    node._support_gate_by_key = {}
    node._watermark = None
    node._publish_observed_suction_domain = False
    for name, value in kwargs.items():
        setattr(node, name, value)
    return node


def inject_images(monkeypatch, module, node, depth, mask, header, intr, rgb=None):
    from luggage_perception.detection_frame_join import stamp_key
    key = stamp_key(header.stamp)
    node._inputs.intrinsics = intr
    image = SimpleNamespace(header=header)
    node._inputs.add_image(key, image)
    node._inputs.add_image(key, image, instance=True)
    node._inputs.add_rgb(key, rgb)
    monkeypatch.setattr(module.adapters, "depth_array_from_msg", lambda msg: depth)
    monkeypatch.setattr(module, "instance_mask", lambda msg: mask)
