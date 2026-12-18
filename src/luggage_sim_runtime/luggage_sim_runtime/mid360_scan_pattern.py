"""Deterministic non-repetitive Livox Mid-360 scan-pattern sampler for Gazebo.

Gazebo Fortress's ``gpu_lidar`` emits a static repeating raster on every scan.
A real Livox Mid-360 produces ~200,000 pts/s (~20,000 pts/frame at 10 Hz) in a
non-repetitive pattern that densely fills its 360° x (-7°..+52°) frustum over
0.5-1.0 s without permanent horizontal blind bands.

Given a dense virtual ``gpu_lidar`` scan (default 720 x 128 = 92,160 rays at
10 Hz, 0.50° x 0.46° angular pitch), this sampler deterministically partitions
all ``N`` ray indices into ``cycle_frames`` (default 5) disjoint, spatially
interleaved strata:
  - Each 10 Hz output frame emits ~N / cycle_frames (~18,432) scattered rays
    across the full FOV (~184k pts/s, matching real Mid-360 throughput).
  - Every ``cycle_frames`` consecutive frames (0.5 s) cover 100% of all ``N``
    virtual directions with zero permanent inter-ring gaps.
  - Raw per-point bytes (any PointCloud2 layout) are preserved verbatim.
"""

from __future__ import annotations

import numpy as np


class Mid360ScanPatternSampler:
    """Partition an incoming dense PointCloud2 payload into non-repetitive frames."""

    def __init__(self, cycle_frames: int = 5, seed: int = 360) -> None:
        if isinstance(cycle_frames, bool) or not isinstance(cycle_frames, int) or cycle_frames < 1:
            raise ValueError("cycle_frames must be a positive integer")
        if isinstance(seed, bool) or not isinstance(seed, int):
            raise ValueError("seed must be an integer")
        self._cycle_frames = cycle_frames
        self._seed = seed
        self._cached_n_points = 0
        self._strata: tuple[np.ndarray, ...] = ()
        self._frame_index = 0

    @property
    def cycle_frames(self) -> int:
        return self._cycle_frames

    @property
    def frame_index(self) -> int:
        return self._frame_index

    def _build_strata(self, n_points: int) -> tuple[np.ndarray, ...]:
        if self._cycle_frames == 1:
            return (np.arange(n_points, dtype=np.int64),)
        rng = np.random.default_rng(self._seed)
        perm = rng.permutation(n_points).astype(np.int64)
        parts = np.array_split(perm, self._cycle_frames)
        # Sort indices within each stratum for cache-friendly contiguous reads
        # while keeping spatial coverage uniformly interleaved across the FOV.
        return tuple(np.sort(part) for part in parts if len(part) > 0)

    def sample_frame(
        self,
        width: int,
        height: int,
        point_step: int,
        row_step: int,
        data: bytes | bytearray | memoryview,
    ) -> tuple[bytes | None, int, str | None]:
        """Select one non-repetitive stratum from a dense PointCloud2 buffer.

        Returns ``(sampled_bytes, out_width, error_reason)``.
        On malformed or truncated input, fails closed with ``(None, 0, reason)``.
        """
        if width <= 0 or height <= 0 or point_step <= 0:
            return None, 0, "malformed_header"
        min_row_step = width * point_step
        if row_step < min_row_step:
            return None, 0, "malformed_step"
        expected_bytes = height * row_step
        raw = memoryview(data)
        if len(raw) < expected_bytes:
            return None, 0, "truncated_payload"

        n_points = width * height
        if n_points != self._cached_n_points:
            self._strata = self._build_strata(n_points)
            self._cached_n_points = n_points
            self._frame_index = 0

        if row_step == min_row_step:
            points = np.frombuffer(raw[:expected_bytes], dtype=np.uint8).reshape(
                (n_points, point_step)
            )
        else:
            rows = np.frombuffer(raw[:expected_bytes], dtype=np.uint8).reshape(
                (height, row_step)
            )
            points = np.ascontiguousarray(rows[:, :min_row_step]).reshape(
                (n_points, point_step)
            )

        idx = self._strata[self._frame_index % len(self._strata)]
        self._frame_index += 1
        sampled = points[idx].tobytes()
        return sampled, int(len(idx)), None


def measured_schedule(offset_ns, directions):
    """Keep only emission timing and unit directions. Never import recorded ranges."""
    offsets = np.asarray(offset_ns)
    rays = np.asarray(directions, dtype=float)
    if (offsets.ndim != 1 or not offsets.size or offsets.dtype.kind != "i"
            or rays.shape != (len(offsets), 3) or not np.isfinite(rays).all()
            or not np.allclose(np.linalg.norm(rays, axis=1), 1., atol=1e-6, rtol=0)
            or offsets.min() < 0 or offsets.max() >= 100_000_000):
        raise ValueError("invalid MID360 schedule")
    order = np.argsort(offsets, kind="stable")
    return offsets[order], rays[order]
