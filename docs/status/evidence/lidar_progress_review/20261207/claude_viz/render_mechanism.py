"""Figure: why the lidar-only map has holes in the +y side wall's surface voxel layer.

Run from any directory:  python3 render_mechanism.py
Writes wall_holes_mechanism.png and wall_holes_mechanism.json next to this script.
"""
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import viz_common as V  # noqa: E402

import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402

LMAX = float(np.log(0.971 / 0.029))
LMIN = float(np.log(0.1192 / 0.8808))
C0 = np.array([V.X0, V.Y0, V.Z0])
XB0, XB1 = -0.20, 0.10       # panel B x range


def slab_cells(o, e, y_lo, y_hi):
    """Cells of the layer [y_lo, y_hi) a ray crosses before its end cell, as octomap's DDA visits them."""
    d = e - o
    ln = np.linalg.norm(d)
    u = d / ln
    if e[1] < y_lo or o[1] >= y_lo:
        return []
    t0 = (y_lo - o[1]) / u[1]
    o2 = o + t0 * u
    k0 = np.floor((o2 - C0) / V.RES).astype(int)
    k1 = np.floor((e - C0) / V.RES).astype(int)
    step = np.sign(u).astype(int)
    with np.errstate(divide="ignore", invalid="ignore"):
        border = C0 + (k0 + 0.5 + 0.5 * step) * V.RES
        tm = np.where(step != 0, (border - o2) / np.where(u == 0, 1, u), np.inf)
        td = np.where(step != 0, V.RES / np.abs(np.where(u == 0, 1, u)), np.inf)
    cur = k0.copy()
    out = []
    for _ in range(400):
        dim = int(np.argmin(tm))
        cur[dim] += step[dim]
        tm[dim] += td[dim]
        if (cur == k1).all() or tm.min() > ln - t0:
            break
        if cur[1] == V.IY_WALL:
            out.append(tuple(cur))
    return out


def main():
    maps = V.load_maps()
    acc = V.load_accounting()
    lidar = maps["E_lidar_only_flip_1207"].reshape(V.NZ, V.NY, V.NX)[:, V.IY_WALL, :]
    o = acc["frame_origin"].astype(np.float64)
    hits = acc["frame_wall_hits"]                      # (n, 3) x,y,z cell idx of this frame's endpoints in the layer
    hx, hz = hits[:, 0], hits[:, 2]
    # spacing of the beam lattice along x (same z row) and along z (same x column)
    gaps_x, gaps_z = [], []
    for z in np.unique(hz):
        xs = np.sort(np.unique(hx[hz == z]))
        gaps_x += np.diff(xs).tolist()
    for x in np.unique(hx):
        zs = np.sort(np.unique(hz[hx == x]))
        gaps_z += np.diff(zs).tolist()
    spacing = dict(endpoints_in_layer=int(len(hits)), distinct_cells=int(len(set(zip(hx.tolist(), hz.tolist())))),
                   gap_along_x_cells_p10_p50_p90=[float(np.percentile(gaps_x, p)) for p in (10, 50, 90)],
                   gap_along_z_cells_p10_p50_p90=[float(np.percentile(gaps_z, p)) for p in (10, 50, 90)])
    # panel B: rays of this frame that end on the wall inside the x range
    rx, ry, rz = acc["frame_rays_x"].astype(np.float64), acc["frame_rays_y"].astype(np.float64), acc["frame_rays_z"].astype(np.float64)
    selr = (ry > 0.955) & (ry < 0.975) & (rx > XB0) & (rx < XB1)
    rays = np.stack([rx[selr], ry[selr], rz[selr]], axis=1)
    crossed = {}
    for e in rays:
        for c in slab_cells(o, e, 0.955, 0.975):
            crossed[(c[0], c[2])] = crossed.get((c[0], c[2]), 0) + 1
    hit_cells_b = set((int(np.floor((e[0] - V.X0) / V.RES)), int(np.floor((e[2] - V.Z0) / V.RES))) for e in rays)
    dist = np.linalg.norm(rays - o, axis=1)
    panel_b = dict(rays=len(rays), crossed_cells=len(crossed), hit_cells=len(hit_cells_b),
                   crossed_without_hit=len(set(crossed) - hit_cells_b),
                   incidence_angle_deg_p10_p50_p90=[float(np.percentile(np.degrees(np.arcsin(np.clip(np.abs(rays[:, 1] - o[1]) / dist, 0, 1))), p))
                                                    for p in (10, 50, 90)],
                   range_m_p10_p50_p90=[float(np.percentile(dist, p)) for p in (10, 50, 90)])
    # panel C: traces
    tr = acc["trace"]
    t = acc["stamps_s"]
    hole_cell, occ_cell = acc["hole_cell"], acc["occ_cell"]
    # panel D: far-end histograms, per frame
    lx, cx = acc["lidar_far_x"], acc["camera_far_x"]
    bins = np.arange(0.60, 0.8001, 0.005)
    hl, _ = np.histogram(lx, bins=bins)
    hc, _ = np.histogram(cx, bins=bins)
    nl, nc = int(acc["n_frames_lidar"]), int(acc["n_frames_camera"])
    frac_l_out = float(((lx >= 0.755)).sum() / max((lx >= 0.715).sum(), 1))
    frac_c_out = float(((cx >= 0.755)).sum() / max((cx >= 0.715).sum(), 1))
    far = dict(lidar_endpoints_x_ge_0p715=int((lx >= 0.715).sum()), lidar_share_at_or_beyond_domain_edge_0p755=round(frac_l_out, 4),
               camera_endpoints_x_ge_0p715=int((cx >= 0.715).sum()), camera_share_at_or_beyond_domain_edge_0p755=round(frac_c_out, 4),
               map_domain_x_max=0.755, voxel_boundary=0.735, flange_surface=0.7249, end_panel_surface=0.7657)

    fig = plt.figure(figsize=(13.6, 9.4))
    gs = fig.add_gridspec(2, 2, left=0.06, right=0.985, top=0.9, bottom=0.17, wspace=0.24, hspace=0.42)
    axA = fig.add_subplot(gs[0, 0])
    axB = fig.add_subplot(gs[0, 1])
    axC = fig.add_subplot(gs[1, 0])
    axD = fig.add_subplot(gs[1, 1])

    # A: one frame's lattice on the wall face
    axA.set_xlim(-0.665, 0.735)
    axA.set_ylim(0.95, 1.55)
    for xv in np.arange(-0.665, 0.7351, 0.02):
        axA.axvline(xv, color="#e6e5e1", lw=0.4, zorder=0)
    for zv in np.arange(0.95, 1.5501, 0.02):
        axA.axhline(zv, color="#e6e5e1", lw=0.4, zorder=0)
    for x, z in zip(hx, hz):
        if 0.95 <= V.Z0 + (z + 0.5) * V.RES <= 1.55 and -0.665 <= V.X0 + (x + 0.5) * V.RES <= 0.735:
            axA.add_patch(Rectangle((V.X0 + x * V.RES, V.Z0 + z * V.RES), V.RES, V.RES, fc=V.INK, ec="none", zorder=2))
    cells_in = int(((hz >= 21) & (hz <= 50) & (hx >= 4) & (hx <= 72)).sum())
    total_in = 30 * 69
    axA.set_title("A  the lidar frame with the most endpoints on this layer (t = %.1f s)\n%d endpoints in this window of %d voxels; "
                  "gaps along x median %.0f mm, along z median %.0f mm" % (
                      acc["frame_stamp_s"], cells_in, total_in, spacing["gap_along_x_cells_p10_p50_p90"][1] * 20,
                      spacing["gap_along_z_cells_p10_p50_p90"][1] * 20), fontsize=9, color=V.INK, loc="left")
    axB.set_xlim(XB0, XB1)
    axB.set_ylim(0.90, 0.995)
    for yv in (0.915, 0.935, 0.955, 0.975):
        axB.axhline(yv, color=V.INK2, lw=0.6, ls=(0, (3, 2)))
    for xv in np.arange(XB0, XB1 + 1e-9, 0.02):
        axB.axvline(xv, color=V.INK2, lw=0.4)
    for (x, z), n in crossed.items():
        if XB0 <= V.X0 + x * V.RES < XB1:
            axB.add_patch(Rectangle((V.X0 + x * V.RES, 0.955), V.RES, 0.02, fc=V.BLUE, ec="none", alpha=0.16, zorder=1))
    axB.axhline(V.Y_SURFACE, color=V.INK, lw=2.2, zorder=4)
    for e in rays:
        d = e - o
        u = d / np.linalg.norm(d)
        p0 = e - 0.16 * u
        if p0[1] < 0.90:
            p0 = e + (0.90 - e[1]) / u[1] * u
        axB.plot([p0[0], e[0]], [p0[1], e[1]], color=V.BLUE, lw=0.7, zorder=3)
        axB.plot([e[0]], [e[1]], marker="o", ms=2.6, mfc=V.CRIT, mec="none", zorder=5)
    axB.set_title("B  same frame, top view at the wall, to scale\n%d beams hit %d voxels; %d more are crossed without an endpoint" % (
                      len(rays), len(hit_cells_b), len(crossed)), fontsize=9, color=V.INK, loc="left")
    axB.set_yticks([0.90, 0.92, 0.94, 0.96, 0.98])
    axB.set_xticks([-0.2, -0.1, 0.0, 0.1])
    axB.text(0.02, 0.975, "thick line: wall surface, y = 0.9697 m. Dashed: voxel faces (20 mm).", transform=axB.transAxes, fontsize=8,
             color=V.INK, va="top", bbox=V.PLATE)
    axB.text(0.02, 0.855, "the surface voxel (y 0.955-0.975) holds 14.7 mm of air in front of the wall;\nbeams slanting to a neighbouring voxel cross that air (blue wash)",
             transform=axB.transAxes, fontsize=8, color=V.INK, va="top", bbox=V.PLATE)
    axB.text(0.98, 0.05, "blue line: a beam, last 16 cm.  red dot: its endpoint.", transform=axB.transAxes,
             fontsize=8, color=V.INK, va="bottom", ha="right", bbox=V.PLATE)

    # C: log-odds traces
    axC.axhline(0, color=V.INK2, lw=0.8)
    axC.axhline(LMAX, color=V.INK2, lw=0.6, ls=(0, (3, 2)))
    axC.axhline(LMIN, color=V.INK2, lw=0.6, ls=(0, (3, 2)))
    axC.plot(t, tr[1], color=V.INK, lw=1.3, label="voxel (%d, %d): occupied at the end" % (occ_cell[0], occ_cell[1]))
    axC.plot(t, tr[0], color=V.CRIT, lw=1.3, label="voxel (%d, %d): 'free' at the end (a hole)" % (hole_cell[0], hole_cell[1]))
    axC.set_xlim(t[0], t[-1])
    axC.set_ylim(LMIN - 0.3, LMAX + 0.4)
    axC.text(t[-1], LMAX, " clamp +3.51 = 9 crossed frames", fontsize=8, color=V.INK2, va="bottom", ha="right")
    axC.text(t[-1], LMIN, " clamp -2.00 = 3 endpoint frames", fontsize=8, color=V.INK2, va="top", ha="right")
    hit, touched = acc["lidar_hit"], acc["lidar_touched"]
    axC.set_title("C  two neighbouring wall voxels: evidence over time\neach frame with an endpoint in the voxel +0.85, each crossed frame -0.41, clamped at +3.51 and -2.00",
                  fontsize=9, color=V.INK, loc="left")
    axC.text(0.21, 0.40, "occupied voxel: endpoint in %d of %d touched frames,\nlongest run without one %d frames\nhole voxel: %d of %d, longest run %d frames" % (
                 hit[occ_cell[1], occ_cell[0]], touched[occ_cell[1], occ_cell[0]], int(acc["lidar_maxrun"][occ_cell[1], occ_cell[0]]),
                 hit[hole_cell[1], hole_cell[0]], touched[hole_cell[1], hole_cell[0]], int(acc["lidar_maxrun"][hole_cell[1], hole_cell[0]])),
             transform=axC.transAxes, fontsize=8, color=V.INK, va="top", bbox=V.PLATE)
    axC.legend(loc="lower left", fontsize=8, frameon=False, bbox_to_anchor=(0.0, 0.08))
    axC.set_xlabel("simulation time (s)", fontsize=9, color=V.INK)
    axC.set_ylabel("log-odds of being occupied", fontsize=9, color=V.INK)

    # D: far-end endpoint histogram
    centers = bins[:-1] + 0.0025
    axD.bar(centers, hl / nl, width=0.0044, color=V.BLUE, alpha=0.85, label="lidar, endpoints per frame (%d frames)" % nl)
    axD.bar(centers, hc / nc, width=0.0044, color=V.INK, alpha=0.35, label="camera, endpoints per frame (%d frames, every third)" % nc)
    for xv, lab in ((0.7249, "frame flange 0.7249"), (0.735, "voxel boundary 0.735"), (0.755, "map edge 0.755"), (0.7657, "end panel 0.7657")):
        axD.axvline(xv, color=V.CRIT if xv == 0.755 else V.INK2, lw=0.9, ls="-" if xv == 0.755 else (0, (3, 2)))
    axD.set_xlim(0.70, 0.79)
    axD.set_xticks([0.70, 0.72, 0.74, 0.76, 0.78])
    axD.set_title("D  the far end (+x): its returns land beyond the map edge\nlidar %.0f%%, camera %.0f%% of returns with x >= 0.715 lie at or beyond x = 0.755" % (
                      100 * frac_l_out, 100 * frac_c_out), fontsize=9, color=V.INK, loc="left")
    axD.legend(loc="upper left", fontsize=8, frameon=False)
    axD.set_xlabel("x of the endpoint in container frame (m)", fontsize=9, color=V.INK)
    axD.set_ylabel("endpoints per frame", fontsize=9, color=V.INK)
    for ax in (axA, axB, axC, axD):
        ax.tick_params(labelsize=8, colors=V.INK)
        for s in ax.spines.values():
            s.set_edgecolor(V.INK2)
    for ax in (axA, axB):
        ax.set_xlabel("x in container frame (m)", fontsize=9, color=V.INK)
    axA.set_ylabel("z (m)", fontsize=9, color=V.INK)
    axB.set_ylabel("y (m)", fontsize=9, color=V.INK)
    fig.suptitle("Why the lidar-only map reads 'free' inside the +y side wall: sparse beams (A) cross more surface voxels than they hit (B); "
                 "a long run of crossed frames undoes earlier hits (C)", fontsize=10.5, color=V.INK, y=0.985)
    fig.text(0.5, 0.098, "A and B are one real lidar-only frame, the one with the most endpoints on this layer (t = %.1f s), sensor at x %.2f, y %.2f, z %.2f m." % (
                 acc["frame_stamp_s"], o[0], o[1], o[2]), ha="center", fontsize=8.5, color=V.INK2)
    fig.text(0.5, 0.066, "C replays every frame with the store's own update rule; it reproduces all 3,657 voxel states of the wall layer.",
             ha="center", fontsize=8.5, color=V.INK2)
    fig.text(0.5, 0.028, "D explains why the far end is not the place to look: its surface sits at x = 0.7657 m, beyond the map's x limit, "
             "so both maps show free voxels up to the edge.", ha="center", fontsize=8.5, color=V.INK2)
    png = os.path.join(V.HERE, "wall_holes_mechanism.png")
    fig.savefig(png, dpi=140)
    bad = V.audit(fig)
    stats = dict(lattice=spacing, panel_b=panel_b, far_end=far, example=dict(hole=acc["hole_cell"].tolist(), occupied=acc["occ_cell"].tolist()),
                 trace_final=[float(tr[0][-1]), float(tr[1][-1])], audit_issues=bad, figure=os.path.basename(png))
    with open(os.path.join(V.HERE, "wall_holes_mechanism.json"), "w") as f:
        json.dump(stats, f, indent=1)
    plt.close(fig)
    print(json.dumps(stats, indent=1))


if __name__ == "__main__":
    main()
