"""Render central X sections from the newly generated native and support records."""

import json
from pathlib import Path
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

folder = Path(sys.argv[1])
volume = np.fromfile(folder / "native.bin", "u1").reshape(159, 197, 149)
cases = json.loads((folder / "result.json").read_text())
for name in "AB":
    data = np.load(folder / (name + ".npz"))
    for plane in ("1", "3"):
        key = "p" + plane + "_"
        identifier, score = cases[name]["tables"][key + "ring4"]["top"][0]
        report = json.loads((folder / (name + key + "report.json")).read_text())
        x, y, _, w, h = data["boxes"][np.flatnonzero(data["id"] == identifier)[0]]
        j = h // 2
        fig, ax = plt.subplots(figsize=(9, 4))
        ax.imshow(
            volume[71:84, y + j, x : x + w],
            origin="lower",
            aspect="auto",
            extent=(0, w * 10, 710, 840),
            cmap=matplotlib.colors.ListedColormap(["#bec5c9", "#fcfcff", "#334159", "#151515"]),
            vmin=0,
            vmax=3,
        )
        for field, color in [("band", "#059669"), ("extra", "#d97706")]:
            idx = np.flatnonzero(report["planes"][plane][field][j])
            ax.scatter((idx + 0.5) * 10, np.full(len(idx), 760), color=color, label=field)
        ax.axhline(770, color="#b91c1c", label="proposed bottom")
        ax.set(
            title=f"{name} P{plane}   {identifier}   {score:.5%} coverage   Y cell {y+j}",
            xlabel="X from footprint grid edge (mm)",
            ylabel="Height above floor (mm)",
        )
        ax.legend(ncol=3)
        fig.tight_layout()
        fig.savefig(folder / (name + key + "section.png"))
        plt.close(fig)
