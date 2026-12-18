import os
from pathlib import Path

import numpy as np

N = 4550
mask = np.load(Path(os.environ["R6"]) / "F03B/live3/candidate/masks.npz")
red = np.zeros((70, 65), bool)
x, y = np.loadtxt("red.txt", dtype=int).T
red[y, x] = True
zones = {
    "roi": np.ones(N, bool),
    "band": mask["p3_band_mask"][:70, :65].ravel(),
    "hole": mask["p3_mask4"][:70, :65].ravel(),
    "red": red.ravel(),
}


def read(mode):
    return {k: v.ravel() for k, v in np.load(mode + ".npz").items()}
