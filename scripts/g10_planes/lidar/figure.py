import os
from pathlib import Path

import numpy as np
from matplotlib import use

from raw import N
from spatial import band, edge, elev

use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.patches import Patch

plt.rcParams.update(
    {
        "font.family": "Noto Sans CJK JP",
        "axes.spines.top": False,
        "axes.spines.right": False,
        "font.size": 11,
        "axes.titleweight": "bold",
        "axes.titlepad": 12,
        "axes.titlelocation": "left",
        "text.color": "#173351",
        "axes.labelcolor": "#173351",
        "axes.edgecolor": "#9aabbe",
        "xtick.color": "#46576a",
        "ytick.color": "#46576a",
    }
)
fig, axes = plt.subplots(1, 2, figsize=(13, 6.6))
fig.subplots_adjust(left=0.065, right=0.97, top=0.79, bottom=0.22, wspace=0.16)
fig.text(
    0.06,
    0.91,
    "P3    |    708 帧纯 LiDAR 的清空位置和冲突分布",
    weight="bold",
    fontsize=19,
)
fig.text(
    0.06,
    0.852,
    "10 mm 栅格     /     斜距 ≥ 0.6 m     /     固定原测量带 967 格     /     每个方格为一个 XY 位置",
    color="#46576a",
    fontsize=12,
)
lab = np.load(Path(os.environ["E"]) / "range-audit.npz")["label"]
dual = np.load("regions.npz")["dual"]
base = band & (lab == "cleared")
conf = band & elev["conflict"]
bounded = np.load("bounded-fixed.npz")
now = np.zeros(N, bool)
now[bounded["cells"]] = bounded["kept"]
assert sum(conf) == 123 and sum(base) == 264


def draw(ax, title, keys, labels, colors):
    img = np.zeros(N, int)
    img[band] = 1
    for j, m in enumerate(keys):
        img[m] = j + 2
    ax.imshow(
        img.reshape(70, 65),
        cmap=ListedColormap(["#ffffff", "#dbe4ed"] + colors),
        vmin=0,
        vmax=len(keys) + 1,
        origin="lower",
        interpolation="nearest",
    )
    ax.set(xlim=(7, 60), ylim=(8, 47), xlabel="X 格", ylabel="Y 格", title=title)
    ax.legend(
        handles=[
            Patch(color=color, label=f"{name}  {sum(m)}")
            for m, name, color in zip(keys, labels, colors)
        ],
        frameon=False,
        ncol=2,
        loc="upper center",
        bbox_to_anchor=(0.5, -0.13),
        fontsize=10,
    )


draw(
    axes[0],
    "原策略的 264 个清空格与 123 个冲突格",
    [base, conf],
    ["曾占用后清空", "高程冲突"],
    ["#137d78", "#c55a22"],
)
draw(
    axes[1],
    "切换 BoundedSurface 后的末态与冲突分类",
    [base & now, base & ~now, conf & dual, conf & edge & ~dual, conf & ~edge],
    ["恢复占用", "仍为 free", "边缘双峰", "边缘未定", "内部未定"],
    ["#137d78", "#4c5796", "#9d253f", "#ea984f", "#79368b"],
)
fig.text(
    0.06,
    0.025,
    "灰色为原带其余位置。边缘按距估计轮廓 20 mm 内划分，双峰来自帧高分布。图中颜色不代表真实承重或净空。",
    fontsize=10,
    color="#46576a",
)
fig.savefig("overlay.png", dpi=175)
fig.savefig("preview.png", dpi=90)
