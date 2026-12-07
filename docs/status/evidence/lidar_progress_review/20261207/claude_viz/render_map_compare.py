"""Figures: occupancy maps by recipe.

Run from any directory:  python3 render_map_compare.py
Writes map_compare_sections.png/.json (top view of the unknown cells below 0.89 m + y-z section at x = -0.435 m, four recipes) and
       map_compare_3d.png/.json (unknown and occupied cells in 3D, three recipes, four angles).
Rows:
  A  camera only, one fixed view (12-05 production run, first map)
  C  camera + lidar, survey v2 (12-06 V2, survey end)
  D  lidar only, survey v2, no flipped views (12-07 stage 1)
  E  lidar only, survey v2, flipped views (12-07)
Grid: 75 x 99 x 74 cells of 0.02 m, origin (-0.745, -0.985, 0.53) in container_link.
"""
import json
import os
import sys
import types

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import viz_common as V  # noqa: E402

import matplotlib  # noqa: E402

matplotlib.use("Agg")
# mpl 3.10 does not bundle mpl_toolkits; point the name at the sibling directory before pyplot (pitfall ledger)
_mt = os.path.join(os.path.dirname(os.path.dirname(matplotlib.__file__)), "mpl_toolkits")
if os.path.isdir(_mt):
    _shim = types.ModuleType("mpl_toolkits")
    _shim.__path__ = [_mt]
    sys.modules["mpl_toolkits"] = _shim
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.colors import LinearSegmentedColormap  # noqa: E402
from matplotlib.patches import Rectangle, Patch  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402

ROWS = [("A_camera_only_single_view_1205", "A", "camera only, one fixed view (12-05 production)"),
        ("C_fused_survey_v2_1206", "C", "camera + lidar, survey v2 (12-06)"),
        ("D_lidar_only_no_flip_1207", "D", "lidar only, survey v2, no flipped views (12-07 stage 1)"),
        ("E_lidar_only_flip_1207", "E", "lidar only, survey v2, flipped views (12-07)")]
ROWS3D = [("A_camera_only_single_view_1205", "A  camera only, one fixed view"),
          ("C_fused_survey_v2_1206", "C  camera + lidar, survey v2"),
          ("E_lidar_only_flip_1207", "E  lidar only, flipped views")]
HULL = dict(x0=-0.745, x1=0.745, y0=-0.985, y1=0.985, z0=0.53, z1=2.01, chamfer_y_floor=0.55, chamfer_z=0.90,
            door_y=(-0.928, 0.398), door_z0=0.597)
SECTION_IX = 15   # y-z section at x = -0.435 m (cell centre), 0.31 m inside the door
Z_LOW = 0.89      # "low" region for the top view: unknown cells below this height


def cmap_ramp():
    return LinearSegmentedColormap.from_list("unknown", ["#ffffff", *V.RAMP])


def draw_hull_top(ax):
    H = HULL
    ax.add_patch(Rectangle((H["x0"], H["y0"]), H["x1"] - H["x0"], H["y1"] - H["y0"], fill=False, ec=V.INK, lw=1.0))
    ax.plot([H["x0"], H["x1"]], [H["chamfer_y_floor"]] * 2, color=V.INK2, lw=0.8, ls=(0, (3, 2)))
    ax.plot([H["x0"]] * 2, list(H["door_y"]), color=V.BLUE, lw=3.0, solid_capstyle="butt")


def sections(maps, W):
    fig = plt.figure(figsize=(10.6, 16.4))
    axes = np.empty((4, 2), dtype=object)
    ROW_TOP, ROW_PITCH, AX_H = 0.945, 0.2085, 0.145   # figure fractions: top of row 0, row pitch (3.42 in), panel height (2.38 in)
    for r in range(4):
        axes[r, 0] = fig.add_axes([0.085, ROW_TOP - r * ROW_PITCH - 0.03 - AX_H, 0.215, AX_H])
        axes[r, 1] = fig.add_axes([0.50, ROW_TOP - r * ROW_PITCH - 0.03 - AX_H, 0.44, AX_H])
    cmap = cmap_ramp()
    ext3 = [V.X0, V.X0 + V.NX * V.RES, V.Y0, V.Y0 + V.NY * V.RES]
    ext_sec = [V.Y0, V.Y0 + V.NY * V.RES, V.Z0, V.Z0 + V.NZ * V.RES]   # section: y horizontal, z vertical
    out = {}
    zlow_layers = int(np.ceil((Z_LOW - V.Z0) / V.RES))
    for r, (key, tag, label) in enumerate(ROWS):
        m = maps[key].reshape(V.NZ, V.NY, V.NX)
        mt = V.metrics(maps[key], W)
        act = m != 3
        col_active = act.any(axis=0)
        low_unk = ((m == 0)[:zlow_layers]).sum(axis=0).astype(float)
        img = np.full((V.NY, V.NX), np.nan)
        img[low_unk > 0] = low_unk[low_unk > 0]
        ax = axes[r, 0]
        ax.imshow(np.where(np.isnan(img), np.nan, img), extent=ext3, origin="lower", cmap=cmap, vmin=0, vmax=18, aspect="equal",
                  interpolation="nearest")
        cmap.set_bad("white")
        inactive_col = ~col_active
        ys, xs = np.nonzero(inactive_col)
        for y, x in zip(ys, xs):
            ax.add_patch(Rectangle((V.X0 + x * V.RES, V.Y0 + y * V.RES), V.RES, V.RES, fc="#fafaf8", ec="none", zorder=0.5))
        draw_hull_top(ax)
        ax.set_xlim(ext3[0] - 0.03, ext3[1] + 0.03)
        ax.set_ylim(ext3[2] - 0.03, ext3[3] + 0.03)
        ax.set_xticks([-0.5, 0.0, 0.5]); ax.set_yticks([-1.0, -0.5, 0.0, 0.5, 1.0])
        ax.set_xlabel("x (m); door on the left", fontsize=8.5, color=V.INK)
        ax.set_ylabel("y (m)", fontsize=8.5, color=V.INK)
        ax.set_title("top view: unknown below %.2f m per column" % Z_LOW, fontsize=9, color=V.INK, loc="left")
        ax2 = axes[r, 1]
        sec = m[:, :, SECTION_IX]              # rows = z, cols = y
        img2 = V.rgb_from_states(sec, None, holes=False)
        free_img = (sec == 1)
        img2[free_img] = np.array([0xE6, 0xF5, 0xEF]) / 255.0   # known-free volume: light tint so it reads against the page
        ax2.imshow(img2, extent=ext_sec, origin="lower", interpolation="nearest", aspect="equal")
        H = HULL
        ax2.add_patch(Rectangle((H["y0"], 1.73), H["y1"] - H["y0"], H["z1"] - 1.73, fill=False, ec=V.INK2, lw=0.8, ls=(0, (3, 2))))
        ax2.plot([H["chamfer_y_floor"], H["y1"]], [H["z0"], H["chamfer_z"]], color=V.INK2, lw=0.8, ls=(0, (3, 2)))
        ax2.add_patch(Rectangle((H["y0"], H["z0"]), H["y1"] - H["y0"], H["z1"] - H["z0"], fill=False, ec=V.INK, lw=1.0))
        ax2.set_xlim(ext_sec[0] - 0.03, ext_sec[1] + 0.03)
        ax2.set_ylim(ext_sec[2], ext_sec[3])
        ax2.set_xticks([-1.0, -0.5, 0.0, 0.5, 1.0]); ax2.set_yticks([0.6, 0.8, 1.0, 1.2, 1.4, 1.6, 1.8, 2.0])
        ax2.set_xlabel("y (m); +y side with the chamfer on the right", fontsize=8.5, color=V.INK)
        ax2.set_ylabel("z (m)", fontsize=8.5, color=V.INK)
        ax2.set_title("section at x = %.3f m: unknown / free / occupied" % (V.X0 + (SECTION_IX + 0.5) * V.RES), fontsize=9, color=V.INK, loc="left")
        for a in (ax, ax2):
            a.tick_params(labelsize=7.5, colors=V.INK)
            for s in a.spines.values():
                s.set_edgecolor(V.INK2)
        title = "%s  unknown %s  |  all-free columns %s / %s  |  unknown below %.2f m: %s  |  door-top unknown: %s" % (
            tag, format(mt["unknown"], ","), format(mt["all_free_columns"], ","), mt["columns"], Z_LOW, format(mt["unknown_below_0p89"], ","),
            format(mt["unknown_door_top"], ","))
        fig.text(0.085, ROW_TOP - r * ROW_PITCH - 0.003, title, fontsize=8.8, color=V.INK, va="bottom")
        out[key] = mt
    handles = [Line2D([0], [0], color=V.INK, lw=1.0, label="container footprint"),
               Line2D([0], [0], color=V.INK2, lw=0.8, ls=(0, (3, 2)), label="chamfer (usable y 0.55 m at floor level) and door-top blind zone"),
               Line2D([0], [0], color=V.BLUE, lw=3.0, label="door opening"),
               Patch(facecolor=V.INK, label="occupied"), Patch(facecolor=V.NEUTRAL, label="unknown"),
               Patch(facecolor="#e6f5ef", label="known free (section)"), Patch(facecolor="#fafaf8", label="outside the container (inactive)")]
    sm = plt.cm.ScalarMappable(cmap=cmap, norm=plt.Normalize(0, 18))
    fig.legend(handles=handles, loc="lower left", ncol=3, fontsize=8, frameon=False, bbox_to_anchor=(0.02, -0.004),
               handlelength=1.6, columnspacing=1.2)
    cax = fig.add_axes([0.70, 0.028, 0.27, 0.008])
    cb = fig.colorbar(sm, cax=cax, orientation="horizontal", ticks=[0, 6, 12, 18])
    cb.ax.tick_params(labelsize=7.5, colors=V.INK)
    fig.suptitle("Occupancy maps of the empty container by recipe (survey end). Blue in the top views is unknown space; darker is more of it",
                 fontsize=10.5, color=V.INK, y=0.995)
    png = os.path.join(V.HERE, "map_compare_sections.png")
    fig.savefig(png, dpi=140)
    bad = V.audit(fig)
    plt.close(fig)
    return out, bad, os.path.basename(png)


def hull_lines():
    H = HULL
    yf, yc, zc = H["chamfer_y_floor"], H["y1"], H["chamfer_z"]
    L = []
    for x in (H["x0"], H["x1"]):
        L.append([(x, H["y0"], H["z0"]), (x, yf, H["z0"]), (x, yc, zc), (x, yc, H["z1"]), (x, H["y0"], H["z1"]), (x, H["y0"], H["z0"])])
    for z, y in ((H["z0"], H["y0"]), (H["z0"], yf), (zc, yc), (H["z1"], H["y0"]), (H["z1"], yc)):
        L.append([(H["x0"], y, z), (H["x1"], y, z)])
    return L


ANGLES = [("iso from west-south", 17, 215), ("side from south", 10, -90), ("rear-to-front from east", 10, 0), ("near-top", 76, -90)]


def views_3d(maps):
    from mpl_toolkits.mplot3d import proj3d  # noqa: E402
    angles = ANGLES
    fig = plt.figure(figsize=(14.6, 12.166))   # square grid cells: 3.377 in x 3.377 in
    gs = fig.add_gridspec(3, 4, left=0.125, right=0.995, top=0.925, bottom=0.07, wspace=0.05, hspace=0.04)
    out = {}
    scale = {}
    H = HULL
    zc = V.Z0 + (np.arange(V.NZ) + 0.5) * V.RES
    yc = V.Y0 + (np.arange(V.NY) + 0.5) * V.RES
    xc = V.X0 + (np.arange(V.NX) + 0.5) * V.RES
    Z, Y, X = np.meshgrid(zc, yc, xc, indexing="ij")
    door_top = (X < -0.145) & (Z >= 1.73)
    where = {}
    for r, (key, label) in enumerate(ROWS3D):
        m = maps[key].reshape(V.NZ, V.NY, V.NX)
        e = (m == 0) & ~door_top
        where[key] = dict(unknown_outside_door_top_zone=int(e.sum()), of_which_plus_y_half=int((e & (Y > 0)).sum()),
                          of_which_minus_y_half=int((e & (Y <= 0)).sum()), of_which_x_lt_m0p3=int((e & (X < -0.3)).sum()),
                          of_which_z_below_0p89=int((e & (Z < Z_LOW)).sum()))
        uz, uy, ux = np.nonzero(m == 0)
        oz, oy, ox = np.nonzero(m == 2)
        cx = lambda i: V.X0 + (i + 0.5) * V.RES
        cy = lambda i: V.Y0 + (i + 0.5) * V.RES
        for c, (name, elev, azim) in enumerate(angles):
            ax = fig.add_subplot(gs[r, c], projection="3d")
            ax.scatter(cx(ux), cy(uy), V.Z0 + (uz + 0.5) * V.RES, s=1.0, c=V.BLUE, linewidths=0, depthshade=False)
            ax.scatter(cx(ox), cy(oy), V.Z0 + (oz + 0.5) * V.RES, s=1.6, c=V.INK, linewidths=0, depthshade=False)
            for line in hull_lines():
                a = np.array(line)
                ax.plot(a[:, 0], a[:, 1], a[:, 2], color=V.INK2, lw=0.7, ls=(0, (3, 2)))
            d = [(H["x0"], H["door_y"][0], H["door_z0"]), (H["x0"], H["door_y"][0], H["z1"]), (H["x0"], H["door_y"][1], H["z1"]),
                 (H["x0"], H["door_y"][1], H["door_z0"])]
            a = np.array(d)
            ax.plot(a[:, 0], a[:, 1], a[:, 2], color=V.BLUE, lw=2.4)
            ax.set_xlim(H["x0"], H["x1"])
            ax.set_ylim(H["y0"], H["y1"])
            ax.set_zlim(H["z0"], H["z1"])
            ax.set_box_aspect((H["x1"] - H["x0"], H["y1"] - H["y0"], H["z1"] - H["z0"]), zoom=1.28)
            ax.set_proj_type("ortho")
            ax.view_init(elev=elev, azim=azim)
            ax.set_xticks([-0.5, 0.0, 0.5]); ax.set_yticks([-0.5, 0.5]); ax.set_zticks([1.0, 1.5])
            ax.tick_params(labelsize=6.5, colors=V.INK, pad=-1)
            if c == 3:
                ax.set_zticklabels([])
            for pane in (ax.xaxis, ax.yaxis, ax.zaxis):
                pane.pane.set_edgecolor("#e6e5e1"); pane.pane.set_alpha(0.0)
            if r == 0:
                ax.set_title("%s (elev %d, azim %d)" % (name, elev, azim), fontsize=8.5, color=V.INK)
            if c == 0:
                pos = ax.get_position()
                fig.text(0.012, pos.y1 - 0.004, label + "\nunknown %s,\noccupied %s" % (format(int((m == 0).sum()), ","), format(int((m == 2).sum()), ",")),
                         fontsize=9, color=V.INK, va="top")
            if r == 0:
                # scale check: projected length in pixels of 1 m along x and y from the box centre
                ctr = np.array([(H["x0"] + H["x1"]) / 2, (H["y0"] + H["y1"]) / 2, (H["z0"] + H["z1"]) / 2])
                fig.canvas.draw()
                lens = {}
                for nm, vec in (("x", np.array([1.0, 0, 0])), ("y", np.array([0, 1.0, 0])), ("z", np.array([0, 0, 1.0]))):
                    p0 = proj3d.proj_transform(*ctr, ax.get_proj())[:2]
                    p1 = proj3d.proj_transform(*(ctr + vec), ax.get_proj())[:2]
                    a0 = ax.transData.transform(p0); a1 = ax.transData.transform(p1)
                    lens[nm] = float(np.hypot(*(a1 - a0)))
                scale[name] = lens
    fig.suptitle("Unknown (blue) and occupied (black) cells, 0.02 m voxels, true scale (x : y : z = 1.49 : 1.97 : 1.48); hull dashed, door opening blue. "
                 "Four angles per recipe.", fontsize=10.5, color=V.INK, y=0.985)
    a, c, e = (where[k] for k, _ in ROWS3D)
    fig.text(0.5, 0.025, "Unknown outside the door-top zone (x < -0.145 m, z >= 1.73 m): camera-only %s cells, %s of them on the +y side; "
             "camera + lidar %s, lidar-only %s, the last with none on the -y side. Counts per layer are in map_compare_3d.json." % (
                 format(a["unknown_outside_door_top_zone"], ","), format(a["of_which_plus_y_half"], ","),
                 format(c["unknown_outside_door_top_zone"], ","), format(e["unknown_outside_door_top_zone"], ",")),
             ha="center", fontsize=8.5, color=V.INK2)
    png = os.path.join(V.HERE, "map_compare_3d.png")
    fig.savefig(png, dpi=140)
    bad = V.audit(fig)
    plt.close(fig)
    return dict(scale_px_per_metre=scale, unknown_outside_door_top_zone=where), bad, os.path.basename(png)


def main():
    maps = V.load_maps()
    W = V.load_reference()
    sec, bad1, f1 = sections(maps, W)
    json.dump(dict(maps=sec, figure=f1, audit_issues=bad1, grid=dict(nx=V.NX, ny=V.NY, nz=V.NZ, res_m=V.RES, origin=[V.X0, V.Y0, V.Z0]),
                   hull=HULL, section_x_index=SECTION_IX), open(os.path.join(V.HERE, "map_compare_sections.json"), "w"), indent=1)
    stats3, bad2, f2 = views_3d(maps)
    stats3.update(dict(figure=f2, audit_issues=bad2, angles=[list(a) for a in ANGLES],
                       per_z_layer=dict((k, [int(v) for v in (maps[k].reshape(V.NZ, V.NY, V.NX) == 0).sum(axis=(1, 2))]) for k, _ in ROWS3D)))
    json.dump(stats3, open(os.path.join(V.HERE, "map_compare_3d.json"), "w"), indent=1)
    print(json.dumps(dict(sections_audit=bad1, views3d_audit=bad2, scale_px_per_metre=stats3["scale_px_per_metre"],
                          unknown_outside_door_top_zone=stats3["unknown_outside_door_top_zone"]), indent=1))


if __name__ == "__main__":
    main()
