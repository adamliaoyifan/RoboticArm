"""Per-acquisition Livox evidence in container XY and metres above floor.

One instance per recording, generation and receipt subset. Transforms map
livox_frame to container_link before crop. Stamps index transforms exactly.
Discard this offline accumulator when the recorded interval ends.
"""
import operator

import numpy as np

from ._g10_voxel import VoxelMap


class Surface:
    def __init__(self, limit, *, source, clock, generation, enabled=True):
        if not source or not clock or generation is None:
            raise ValueError("missing source identity")
        self._identity = dict(source=source, clock=clock, generation=generation)
        self._frames = {}
        self._model = VoxelMap(limit) if enabled else None
        self.reason = None if enabled else "disabled"

    def invalidate(self, reason):
        if reason not in ("generation", "removal", "reset"):
            raise ValueError(reason)
        self.reason = reason
        self._model = None
        self._frames.clear()

    def update(self, xyz, stamp_ns, transform, generation):
        if self.reason:
            return 0
        if generation != self._identity["generation"]:
            self.invalidate("generation")
            return 0
        stamp = operator.index(stamp_ns)
        if not 0 < stamp < 2**63:
            raise ValueError("invalid stamp")
        tf = np.asarray(transform, dtype=np.float64)
        if tf.shape != (4, 4) or not np.isfinite(tf).all() or tuple(tf[3]) != (0, 0, 0, 1):
            raise ValueError("missing or invalid TF")
        points = np.ascontiguousarray(xyz, dtype=np.float32)
        identity = (tf.tobytes(), points.tobytes())
        if points.ndim != 2 or points.shape[1] != 3:
            raise ValueError("expected N x 3")
        if stamp in self._frames:
            if self._frames[stamp] != identity:
                raise ValueError("conflicting duplicate stamp")
            return 0
        used = self._model.update(points, stamp)
        self._frames[stamp] = identity
        return used

    def snapshot(self):
        if self.reason:
            raise ValueError(self.reason)
        return self._model.snapshot()

    def evidence(self):
        if self.reason or not self._frames:
            raise ValueError(self.reason or "empty")
        count, first, last = self._model.provenance()
        stamps = np.array(list(self._frames), dtype=np.int64)
        transforms = np.frombuffer(b''.join(t for t, _ in self._frames.values()), '<f8')
        return dict(**self._identity, historical=True, frame_count=count,
                    first_ns=first, last_ns=last, stamps_ns=stamps,
                    start_ns=stamps.min(), end_ns=stamps.max(),
                    transforms=transforms.reshape(-1, 4, 4))
