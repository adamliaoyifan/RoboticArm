"""Read-only pickup session. Nominal TF and all mapper inputs stay untouched."""
from collections import OrderedDict
import json
from threading import Lock

import cv2
import numpy as np

from luggage_description.sensor_extrinsics import CAMERA
from .pickup_floor import PickupFloorSession


class PickupPreview:
    def __init__(self, profile, *, uld_size_xy=None):
        self._uld_half = None
        if uld_size_xy is not None:
            size = np.asarray(uld_size_xy, dtype=float)
            if size.shape != (2,) or not np.isfinite(size).all() or np.any(size <= 0):
                raise ValueError("PICKUP_INVALID_ULD_SIZE")
            self._uld_half = size / 2
        self.profile = profile
        self.delta = profile.camera_correction()
        self._affine = self.delta[:3].copy()
        self._affine[:, :3] *= profile.gain
        # Depth is uint16. Round once per representable input, outside the frame loop.
        lut = np.rint(np.arange(65536) * profile.gain)
        self._max_input = np.searchsorted(lut, 65535, side="right")
        self._lut = lut.clip(0, 65535).astype(np.uint16)
        self.floor = PickupFloorSession()
        self._lock = Lock()
        self._receipts = OrderedDict()
        self._invalid = False

    def _validate(self, frame, intr=None):
        if frame != CAMERA:
            raise ValueError("PICKUP_OPTICAL_FRAME_MISMATCH")
        if intr is not None:
            k = self.profile.intrinsics
            if not np.allclose([intr.fx, intr.fy, intr.cx, intr.cy],
                               [k[0], k[4], k[2], k[5]], rtol=0, atol=1e-5):
                raise ValueError("PICKUP_INTRINSICS_MISMATCH")

    def image(self, depth_mm, intr, frame):
        """Preserve millimetre encoding and invalid zero, including for suction."""
        self._validate(frame, intr)
        if depth_mm.dtype != np.uint16 or depth_mm.shape != (intr.height, intr.width):
            raise ValueError("PICKUP_ALIGNED_DEPTH_REQUIRED")
        if self._max_input < 65536 and depth_mm.max() >= self._max_input:
            raise ValueError("PICKUP_DEPTH_OVERFLOW")
        return self._lut[depth_mm]

    @staticmethod
    def support_depth(depth_mm, labels):
        """Use the same-stamp semantic raster, never the previous cargo mask."""
        from .semantic_segmenter import LABEL_CARGO, LABEL_ROBOT_ARM
        if labels is None or labels.shape != depth_mm.shape:
            raise ValueError("PICKUP_FLOOR_MASK_MISMATCH")
        return np.where((labels == LABEL_CARGO) | (labels == LABEL_ROBOT_ARM), 0, depth_mm)

    def points(self, xyz, frame, intr=None):
        """Correct deprojected raw points in nominal optical coordinates."""
        self._validate(frame, intr)
        xyz = np.asarray(xyz)
        if xyz.ndim != 2 or xyz.shape[1] != 3 or xyz.dtype.kind != "f":
            raise ValueError("PICKUP_OPTICAL_POINTS_REQUIRED")
        if not len(xyz):
            return xyz
        return cv2.transform(xyz.reshape(-1, 1, 3), self._affine).reshape(-1, 3)

    def _check_station(self, top, margin, container_from_world):
        """Negative gate only. The ULD cannot supply any part of the pickup annulus."""
        if self._uld_half is None:
            return
        tf = container_from_world
        if tf is None or not np.isfinite(tf).all() or not np.isclose(tf[2, 2], 1., atol=1e-6):
            raise ValueError("PICKUP_CONTAINER_TF_UNAVAILABLE")
        center = tf[:2, :2] @ top.center_xy + tf[:2, 3]
        c, s = np.cos(top.yaw), np.sin(top.yaw)
        axes = tf[:2, :2] @ np.array([[c, -s], [s, c]])
        ring = np.array([top.width, top.depth]) / 2 + margin
        if np.all(np.abs(center) <= self._uld_half + np.abs(axes) @ ring):
            raise ValueError("PICKUP_REGION_OVERLAPS_ULD")

    def measurement(self, stamp_ns, instance_id, generation, camera_epoch, base_from_world,
                    container_from_world=None):
        """One acquisition in the fixed pickup station, independent of box lifetime."""
        key = (stamp_ns, instance_id, generation)
        identity = f"{self.profile.profile_sha256}/{CAMERA}/{camera_epoch}"

        def support(points, top, config):
            with self._lock:
                if self._invalid:
                    raise ValueError("PICKUP_FLOOR_RESTART_REQUIRED")
                if base_from_world is None:
                    raise ValueError("PICKUP_BASE_TF_UNAVAILABLE")
                self._check_station(top, config.support_outer_margin, container_from_world)
                try:
                    result = self.floor.support(points, top, stamp_ns=stamp_ns,
                                                identity=identity, config=config,
                                                base_from_station=base_from_world)
                except ValueError:
                    if self.floor.issue_count and self.floor.reference is None:
                        self._invalid = True
                        self._receipts.clear()
                    raise
                self._receipts[key] = self.floor.reference.sha256
                # Only recent observations can still be selected by DetectLuggage.
                if len(self._receipts) > 64:
                    self._receipts.popitem(last=False)
                return result

        return support

    @property
    def invalid(self):
        with self._lock:
            return self._invalid

    def clear_receipts(self):
        with self._lock:
            self._receipts.clear()

    def reset_camera(self):
        """A new camera epoch requires a fresh measured station floor."""
        with self._lock:
            self._receipts.clear()
            self.floor.invalidate()

    def receipt(self, stamp_ns, instance_id, generation):
        with self._lock:
            digest = self._receipts.get((stamp_ns, instance_id, generation))
            if not digest or not instance_id or not generation:
                raise ValueError("PICKUP_MEASUREMENT_UNAVAILABLE")
            return json.dumps(dict(stamp_ns=stamp_ns, instance_id=instance_id,
                                   generation=generation, profile_sha256=self.profile.profile_sha256,
                                   floor_sha256=digest))
