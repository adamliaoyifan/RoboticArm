"""Shared data, palette and audits for the occupancy-map comparison figures.

Data files next to this module, written by extract/viz_prep.py from the review tool's decoded maps and the
sensor-window bags (extract/extract_rays.py, wall_account_exact.py, wall_trace.py; paths as run on 12-07):
  map_states.npz          five survey-end maps as flat uint8 arrays (0 unknown, 1 free, 2 occupied, 3 inactive)
  structure_reference.npz W: cells occupied in >= 3 of six survey-end maps, layers >= 1
  wall_accounting.npz     per-cell hit / crossing frame counts of the +y wall surface layer, one lidar frame
"""
import json
import os

import numpy as np
import matplotlib
import matplotlib.text

HERE = os.path.dirname(os.path.abspath(__file__))
NZ, NY, NX = 74, 99, 75
RES = 0.02
X0, Y0, Z0 = -0.745, -0.985, 0.53
IY_WALL = 97                      # +y wall surface layer, y in [0.955, 0.975)
Y_SURFACE = 0.9697                # +y wall inner surface, container mesh
HIT = np.log(0.7 / 0.3)
MISS = np.log(0.4 / 0.6)
HIT_SHARE = -MISS / (HIT - MISS)  # hits must exceed this share of touched frames to stay occupied (0.323)

INK = "#0b0b0b"
INK2 = "#52514e"
BLUE = "#2a78d6"
AQUA = "#1baf7a"
CRIT = "#d03b3b"
NEUTRAL = "#efeeea"
RAMP = ("#cde2fb", "#86b6ef", "#3987e5", "#1c5cab", "#104281")
PLATE = dict(facecolor="white", edgecolor="none", alpha=0.88, pad=2.0)

RECIPES = [
    ("A_camera_only_single_view_1205", "A  camera only, one fixed view (12-05 production)"),
    ("B_fused_survey_v2_1201", "B  camera + lidar, survey v2 (12-01 campaign02)"),
    ("C_fused_survey_v2_1206", "C  camera + lidar, survey v2 (12-06 V2)"),
    ("D_lidar_only_no_flip_1207", "D  lidar only, survey v2, no flipped views (12-07 stage 1)"),
    ("E_lidar_only_flip_1207", "E  lidar only, survey v2, flipped views (12-07)"),
]


def load_maps():
    d = np.load(os.path.join(HERE, "map_states.npz"))
    return {k: d[k] for k in d.files}


def load_reference():
    return np.load(os.path.join(HERE, "structure_reference.npz"))["W"]


def load_accounting():
    return dict(np.load(os.path.join(HERE, "wall_accounting.npz")))


def metrics(flat, W):
    m = flat.reshape(NZ, NY, NX)
    z = np.arange(NZ) * RES + Z0 + RES / 2
    x = np.arange(NX) * RES + X0 + RES / 2
    Z, Y, X = np.meshgrid(z, np.arange(NY) * RES + Y0 + RES / 2, x, indexing="ij")
    act, free, unk, occ = m != 3, m == 1, m == 0, m == 2
    cols = act.any(axis=0)
    door_top = (X < -0.145) & (Z >= 1.73)
    W3 = W.reshape(NZ, NY, NX)
    return dict(
        unknown=int(unk.sum()), occupied=int(occ.sum()), free=int(free.sum()),
        all_free_columns=int((((free | ~act).all(axis=0)) & cols).sum()), columns=int(cols.sum()),
        unknown_door_top=int((unk & door_top).sum()),
        unknown_below_0p89=int((unk & (Z < 0.89) & ~door_top).sum()),
        unknown_deep_x_gt_0p25=int((unk & (X > 0.25) & ~door_top).sum()),
        unknown_per_z_layer=[int(v) for v in unk.sum(axis=(1, 2))],
        structure_cells=int(W.sum()),
        structure_marked_occupied=int((occ & W3).sum()),
        structure_marked_free=int((free & W3).sum()),
        structure_unknown=int((unk & W3).sum()),
        occupied_not_structure=int((occ & ~W3).sum()),
    )


def rgb_from_states(m, W3=None, holes=True):
    """(NZ, NX) slice -> RGB image; a free cell that is structure is a hole (CRIT)."""
    img = np.ones(m.shape + (3,))
    img[m == 0] = np.array([0xEF, 0xEE, 0xEA]) / 255.0
    img[m == 3] = np.array([0xFA, 0xFA, 0xF8]) / 255.0
    img[m == 2] = np.array([0x0B, 0x0B, 0x0B]) / 255.0
    if holes and W3 is not None:
        img[(m == 1) & W3] = np.array([0xD0, 0x3B, 0x3B]) / 255.0
    return img  # row 0 = lowest z layer; draw with origin="lower"


def audit(fig, renderer=None):
    """Full-artist text audit: figure-edge clip, pairwise overlap, own-axes overrun, cross-axes."""
    fig.canvas.draw()
    rend = renderer or fig.canvas.get_renderer()
    items = [(t.get_text().split("\n")[0], t.get_window_extent(rend), t)
             for t in fig.findobj(matplotlib.text.Text)
             if t.get_visible() and t.get_text().strip()]
    bad = 0
    for label, bb, _ in items:
        if bb.x0 < 1 or bb.x1 > fig.bbox.x1 - 1 or bb.y0 < 1 or bb.y1 > fig.bbox.y1 - 1:
            print("CLIP", repr(label)); bad += 1
    for i in range(len(items)):
        for j in range(i + 1, len(items)):
            l1, b1, _ = items[i]
            l2, b2, _ = items[j]
            ox = min(b1.x1, b2.x1) - max(b1.x0, b2.x0)
            oy = min(b1.y1, b2.y1) - max(b1.y0, b2.y0)
            if ox > 2 and oy > 2 and ox * oy > 0.10 * min(b1.width * b1.height, b2.width * b2.height):
                print("OVERLAP", repr(l1), "<->", repr(l2)); bad += 1
    for ax in fig.axes:
        ab = ax.get_window_extent(rend)
        for t in ax.texts:
            if t.get_text().strip():
                bb = t.get_window_extent(rend)
                if max(bb.x1 - ab.x1, ab.x0 - bb.x0) > 2:
                    print("OVERRUN", repr(t.get_text()[:40])); bad += 1
        for other in fig.axes:
            if other is ax:
                continue
            ob = other.get_window_extent(rend)
            for t in ax.texts:
                if t.get_text().strip() and t.get_window_extent(rend).overlaps(ob):
                    print("CROSS", repr(t.get_text()[:40])); bad += 1
    print("AUDIT:", "CLEAN" if bad == 0 else bad)
    return bad


def probe(fig, ax, png, xd, yd):
    from PIL import Image
    im = Image.open(png).convert("RGB")
    sx = im.size[0] / fig.bbox.x1
    H = fig.bbox.y1 * sx
    ab = ax.get_window_extent()
    x0, x1 = ax.get_xlim()
    y0, y1 = ax.get_ylim()
    xp = (ab.x0 + (xd - x0) / (x1 - x0) * ab.width) * sx
    yp = (ab.y0 + (yd - y0) / (y1 - y0) * ab.height) * sx
    return im.getpixel((int(xp), int(H - yp)))

