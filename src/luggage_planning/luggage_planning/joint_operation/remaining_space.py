"""Pure O(nx*ny) shape metrics over known-free cells, used after certification."""
from collections import deque
import numpy as np


def largest_rectangle_area(free):
    free = np.asarray(free, dtype=bool)
    heights = [0] * free.shape[1]
    largest = 0
    for row in free:
        heights = [h+1 if available else 0 for h, available in zip(heights, row)]
        stack = []
        for end, height in enumerate([*heights, 0]):
            begin = end
            while stack and stack[-1][1] > height:
                begin, old_height = stack.pop()
                largest = max(largest, old_height * (end-begin))
            stack.append((begin, height))
    return largest


def opening_connected_cells(free, opening_columns=None):
    """Flood from the actual aperture projection on the container's -X side.

    The explicit mask is lateral only: this is a 2D ranking heuristic, not a
    proof that a payload or arm can traverse the opening. None is the full-width
    rectangular-fixture convention; production supplies its scene aperture.
    """
    free = np.asarray(free, dtype=bool)
    if free.ndim != 2:
        raise ValueError('TWO_DIMENSIONAL_FREE_MASK_REQUIRED')
    columns = np.ones(free.shape[1], dtype=bool) if opening_columns is None else np.asarray(opening_columns, dtype=bool)
    if columns.shape != (free.shape[1],):
        raise ValueError('APERTURE_COLUMN_MASK_SHAPE')
    visited = np.zeros_like(free)
    pending = deque()
    if len(free):
        for y in np.flatnonzero(free[0] & columns):
            visited[0, y] = True
            pending.append((0, int(y)))
    while pending:
        x, y = pending.popleft()
        for a, b in ((x-1, y), (x+1, y), (x, y-1), (x, y+1)):
            if (0 <= a < free.shape[0] and 0 <= b < free.shape[1]
                    and free[a, b] and not visited[a, b]):
                visited[a, b] = True
                pending.append((a, b))
    return visited


def remaining_space_quality(free, opening_columns=None):
    connected = opening_connected_cells(free, opening_columns)
    return largest_rectangle_area(connected), int(connected.sum())


def aperture_columns(aperture, origin_xy_container, resolution, count):
    """Project the configured aperture to lateral cell centres; no hull guess."""
    points = np.zeros((count, 3))
    points[:, 0] = aperture.origin[0]
    points[:, 1] = origin_xy_container[1] + (np.arange(count) + .5) * resolution
    points[:, 2] = aperture.origin[2]
    lateral = ((points - aperture.origin) @ aperture.axes)[:, 1]
    return (lateral >= aperture.lower[0]) & (lateral <= aperture.upper[0])
