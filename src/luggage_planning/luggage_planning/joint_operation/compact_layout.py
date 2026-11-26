"""Snapshot-local packing hints. No motion authority, inferred free space or I/O.

Rectangles use container XY grid edges; surface heights/bottom are floor-relative.
They are 2D proposal regions, not a proof of vertical clearance or support.
"""
from dataclasses import dataclass
import numpy as np


def maximal_free_rectangles(free, stop_requested=lambda: False):
    """Yield inclusion-maximal (x0,y0,x1,y1) rectangles of known-free cells.

    Histogram stacks enumerate horizontally maximal rectangles. A next-row
    prefix rejects rectangles extendable downwards; the minimum histogram
    height already prevents upward extension. O(nx*ny) work, O(ny) scratch.
    Cancellation truncates proposals only; callers retain their other streams.
    """
    free = np.asarray(free, dtype=bool)
    heights = np.zeros(free.shape[1], dtype=int)
    for x, row in enumerate(free):
        if stop_requested():
            return
        heights = np.where(row, heights + 1, 0)
        next_blocked = np.r_[0, np.cumsum(~free[x+1])] if x+1 < len(free) else None
        stack = []
        for end, height in enumerate([*heights, 0]):
            begin = end
            while stack and stack[-1][1] > height:
                begin, old = stack.pop()
                if next_blocked is None or next_blocked[end] != next_blocked[begin]:
                    yield (x+1-int(old), begin, x+1, end)
            if height and (not stack or stack[-1][1] < height):
                stack.append((begin, int(height)))


@dataclass(frozen=True)
class SideGap:
    distance_m: float
    overlap_m: float
    source: str


class MeasuredBoundaries:
    """Occupied-cell exposed faces, excluding unknown and support below bottom.

    Distances refer to observed grid faces, not unmeasured true box surfaces.
    A different-height neighbor still counts when its top is above the bottom.
    Grid faces are merged along each straight boundary to avoid rewarding voxel
    resolution instead of actual side alignment. Static hull gap stays separate.
    """
    def __init__(self, states, heights, bottom, origin, resolution):
        occupied = (np.asarray(states) == 'occupied') & (np.asarray(heights) > bottom+1e-9)
        self.faces = []
        for axis in (0, 1):
            grid = occupied if axis == 0 else occupied.T
            for side in (-1, 1):
                neighbor = np.zeros_like(grid)
                if side == -1:
                    neighbor[1:] = grid[:-1]
                else:
                    neighbor[:-1] = grid[1:]
                exposed = grid & ~neighbor
                for line in np.flatnonzero(exposed.any(axis=1)):
                    transitions = np.diff(np.r_[False, exposed[line], False].astype(int))
                    for first, stop in zip(np.flatnonzero(transitions == 1), np.flatnonzero(transitions == -1)):
                        coordinate = origin[axis] + (line+(side == 1))*resolution
                        lo, hi = origin[1-axis]+np.array((first, stop))*resolution
                        self.faces.append((axis, side, coordinate, lo, hi))

        self.faces = np.asarray(self.faces, dtype=float).reshape((-1, 5))

    def gap(self, low, high):
        if not len(self.faces):
            return None
        low, high = np.asarray(low), np.asarray(high)
        axes = self.faces[:, 0].astype(int)
        positive = self.faces[:, 1] == 1
        distances = np.where(positive, low[axes]-self.faces[:, 2],
                             self.faces[:, 2]-high[axes])
        overlap = np.minimum(high[1-axes], self.faces[:, 4])-np.maximum(low[1-axes], self.faces[:, 3])
        eligible = (distances >= -1e-9) & (overlap > 0)
        if not eligible.any():
            return None
        distances, overlap = np.maximum(0., distances[eligible]), overlap[eligible]
        distance = float(np.min(distances))
        shared = float(np.max(overlap[distances == distance]))
        return SideGap(distance, shared, 'observed_occupied_grid_face')
