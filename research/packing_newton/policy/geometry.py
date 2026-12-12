"""Nominal known-free checks over native [world,z,y,x] states.

The inputs contain no policy, ranking, fixture name, support or expected
outcome. XYZ bounds are half-open. Code 0 is free, 1 unknown, 2 occupied,
3 unverified. Inactive cells are unknown even if a stale byte reads free.
"""
import numpy as np


def validate(states, active, bounds):
    if (states.ndim != 4 or states.dtype != np.uint8 or active.dtype != np.uint8
            or states.shape != active.shape or min(states.shape) <= 0
            or bounds.ndim != 3 or bounds.shape[0] != len(states)
            or bounds.shape[1] == 0 or bounds.shape[2] != 6 or bounds.dtype != np.int32):
        raise ValueError('INVALID_NOMINAL_VOLUME_INPUT')


def cpu(states, active, bounds):
    """Evaluate complete world groups by indexing their observed voxel patches."""
    validate(states, active, bounds)
    start, stop = bounds[:, :, :3], bounds[:, :, 3:]
    valid = ((start >= 0) & (start < stop) & (stop <= states.shape[:0:-1])).all(axis=2)
    result = np.full(bounds.shape[:2], 3, dtype=np.int32)
    world, slot = np.nonzero(valid)
    if not len(world):
        return result
    lower = start[world, slot]
    size = stop[world, slot] - lower
    # Repeat the last intersected voxel when a patch is shorter than the
    # largest one. Repetition preserves both existential checks.
    dx, dy, dz = size.max(axis=0)
    offsets = np.indices((dx, dy, dz), dtype=np.int32).reshape(3, -1)
    x, y, z = [lower[:, i, None] + np.minimum(offsets[i], size[:, i, None]-1) for i in range(3)]
    index = (world[:, None], z, y, x)
    values = states[index]
    unknown = ((active[index] == 0) | ((values != 1) & (values != 2))).any(axis=1)
    occupied = (values == 2).any(axis=1)
    result[world, slot] = np.where(unknown, 1, np.where(occupied, 2, 0))
    return result


class Device:
    """Upload the immutable pool once. Transfer only row IDs and decisions per batch."""

    def __init__(self, states, active, bounds, device='cuda:0'):
        validate(states, active, bounds)
        import warp as wp
        from .kernel import query

        self.device = wp.get_device(device)
        if not self.device.is_cuda:
            raise ValueError('CUDA_REQUIRED')
        self.kernel = query
        self.inputs = [wp.array(a, dtype=dtype, device=self.device)
                       for a, dtype in ((states, wp.uint8), (active, wp.uint8), (bounds, wp.int32))]
        self.worlds, self.slots = bounds.shape[:2]
        wp.synchronize_device(self.device)

    def evaluate(self, indices):
        """A partial tail has exactly its live rows. No padded world is scheduled."""
        import warp as wp
        if (indices.dtype != np.int32 or indices.ndim != 1 or not indices.size
                or indices.min() < 0 or indices.max() >= self.worlds):
            raise ValueError('INVALID_WORLD_INDICES')
        rows = wp.array(indices, dtype=wp.int32, device=self.device)
        result = wp.empty((len(indices), self.slots), dtype=wp.int32, device=self.device)
        wp.launch(self.kernel, dim=result.shape, inputs=[*self.inputs, rows],
                  outputs=[result], device=self.device)
        wp.synchronize_device(self.device)
        return result.numpy()
