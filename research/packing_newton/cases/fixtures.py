"""NP-v1 T micro-scenes. These synthetic inputs carry no registered cargo."""
import numpy as np


DIMENSIONS = (.12, .10, .10)
SIZE = (.8, .8, 1.)
RESOLUTION = .02


def cells(name):
    if name not in ('flat', 'below', 'above', 'free', 'unknown'):
        raise ValueError('UNKNOWN_T_FIXTURE')
    grid = np.ones((50, 40, 40), dtype=np.uint8)
    if name in ('flat', 'below', 'above'):
        grid[:10, 12:28, 12:28] = 2
    if name == 'below':
        grid[:9, 12:28, 12:28] = 0
    if name == 'above':
        grid[11, 12:28, 12:28] = 0
    if name == 'unknown':
        grid[:] = 0
    return grid
