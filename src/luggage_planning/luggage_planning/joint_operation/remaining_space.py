"""Pure O(nx*ny) shape metrics over known-free cells, used after certification."""
from collections import deque
import numpy as np


def remaining_space_quality(free):
    free = np.asarray(free, dtype=bool)
    if free.ndim != 2:
        raise ValueError('TWO_DIMENSIONAL_FREE_MASK_REQUIRED')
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
    visited = np.zeros_like(free)
    pending = deque()
    if len(free):
        for y in np.flatnonzero(free[0]):
            visited[0, y] = True
            pending.append((0, int(y)))
    opening_area = 0
    while pending:
        x, y = pending.popleft()
        opening_area += 1
        for a, b in ((x-1, y), (x+1, y), (x, y-1), (x, y+1)):
            if (0 <= a < free.shape[0] and 0 <= b < free.shape[1]
                    and free[a, b] and not visited[a, b]):
                visited[a, b] = True
                pending.append((a, b))
    return largest, opening_area
