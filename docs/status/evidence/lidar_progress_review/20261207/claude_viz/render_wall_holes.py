"""Figure: the +y side wall's surface voxel layer, camera+lidar map against lidar-only map.

Run from any directory:  python3 render_wall_holes.py
Writes wall_holes_face.png and wall_holes_face.json next to this script.
Layer shown: cell index 97 in y, i.e. y in [0.955, 0.975) m; the wall surface is at y = 0.9697 m.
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
from matplotlib.colors import to_rgb  # noqa: E402
from matplotlib.patches import Patch, Rectangle  # noqa: E402

FUSED = "C_fused_survey_v2_1206"
LIDAR = "E_lidar_only_flip_1207"
WALL_X0, WALL_X1 = -0.665, 0.735          # dashed lines: wall exists for cell indices 4..72
REGION = (slice(3, 71), slice(4, 73))      # z idx 3..70, x idx 4..72: every count below uses this region


def med(a):
    return float(np.median(a)) if len(a) else None


def pctl(a, p):
    return float(np.percentile(a, p)) if len(a) else None


def main():
    maps = V.load_maps()
    W = V.load_reference().reshape(V.NZ, V.NY, V.NX)
    acc = V.load_accounting()
    fused = maps[FUSED].reshape(V.NZ, V.NY, V.NX)[:, V.IY_WALL, :]
    lidar = maps[LIDAR].reshape(V.NZ, V.NY, V.NX)[:, V.IY_WALL, :]
    Wl = W[:, V.IY_WALL, :]
    hit, touched = acc["lidar_hit"], acc["lidar_touched"]
    chit, ctouched = acc["cam_hit"], acc["cam_touched"]
    reg = np.zeros(hit.shape, bool)
    reg[REGION] = True
    reg &= (lidar != 3)
    share = np.full(hit.shape, np.nan)
    share[touched > 0] = hit[touched > 0] / touched[touched > 0]

    def counts(m):
        return dict(occupied=int((m[reg] == 2).sum()), free=int((m[reg] == 1).sum()),
                    unknown=int((m[reg] == 0).sum()), holes=int(((m == 1) & Wl & reg).sum()),
                    structure_occupied=int(((m == 2) & Wl & reg).sum()))

    cf, cl = counts(fused), counts(lidar)
    holes = (lidar == 1) & Wl & reg
    occ = (lidar == 2) & reg
    fh = (fused == 1) & Wl & reg
    fo = (fused == 2) & Wl & reg
    model_ok = int((reg & ((acc["lidar_L"] > 0) == occ)).sum())
    stats = dict(
        layer=dict(y_lo=V.Y0 + V.IY_WALL * V.RES, y_hi=V.Y0 + (V.IY_WALL + 1) * V.RES, surface_y=V.Y_SURFACE,
                   air_in_front_of_the_surface_inside_the_voxel_m=round(V.Y_SURFACE - (V.Y0 + V.IY_WALL * V.RES), 4),
                   wall_material_inside_the_voxel_m=round(V.Y0 + (V.IY_WALL + 1) * V.RES - V.Y_SURFACE, 4)),
        update_rule=dict(log_odds_hit=round(V.HIT, 4), log_odds_crossed=round(V.MISS, 4),
                         clamp=[round(np.log(0.1192 / 0.8808), 3), round(np.log(0.971 / 0.029), 3)],
                         clamp_applied="after every frame, as the store does"),
        region=dict(z_idx=[3, 70], x_idx=[4, 72], cells=int(reg.sum()), wall_x_extent=[WALL_X0, WALL_X1 + V.RES]),
        fused_map=cf, lidar_map=cl,
        frames=dict(lidar=int(acc["n_frames_lidar"]), camera=int(acc["n_frames_camera"])),
        lidar_hole_voxels=dict(cells=int(holes.sum()), hit_frames_p10_p50_p90=[pctl(hit[holes], 10), med(hit[holes]), pctl(hit[holes], 90)],
                               touched_frames_p10_p50_p90=[pctl(touched[holes], 10), med(touched[holes]), pctl(touched[holes], 90)],
                               hit_share_p10_p50_p90=[pctl(share[holes], 10), med(share[holes]), pctl(share[holes], 90)],
                               never_hit=int((holes & (hit == 0)).sum())),
        lidar_occupied_voxels=dict(cells=int(occ.sum()), hit_frames_p10_p50_p90=[pctl(hit[occ], 10), med(hit[occ]), pctl(hit[occ], 90)],
                                   touched_frames_p10_p50_p90=[pctl(touched[occ], 10), med(touched[occ]), pctl(touched[occ], 90)],
                                   hit_share_p10_p50_p90=[pctl(share[occ], 10), med(share[occ]), pctl(share[occ], 90)],
                                   never_hit=int((occ & (hit == 0)).sum())),
        lidar_longest_run_of_touched_frames_without_a_hit=dict(
            holes_p10_p50_p90=[pctl(acc["lidar_maxrun"][holes], 10), med(acc["lidar_maxrun"][holes]), pctl(acc["lidar_maxrun"][holes], 90)],
            occupied_p10_p50_p90=[pctl(acc["lidar_maxrun"][occ], 10), med(acc["lidar_maxrun"][occ]), pctl(acc["lidar_maxrun"][occ], 90)]),
        camera_wall_voxels_marked_occupied=dict(cells=int(fo.sum()), hit_frames_median=med(chit[fo]), touched_frames_median=med(ctouched[fo]),
                                                never_hit=int((fo & (chit == 0)).sum())),
        camera_hole_voxels=dict(cells=int(fh.sum()), hit_frames_median=med(chit[fh]) if fh.any() else None,
                                never_hit=int((fh & (chit == 0)).sum())),
        frame_by_frame_model=dict(cells_matching_the_map=model_ok, cells=int(reg.sum()),
                                  note="per-frame hit/crossing update with clamping, rays re-traversed as octomap::computeRayKeys does"),
        example_cells=dict(hole_xz_idx=acc["hole_cell"].tolist(), occupied_xz_idx=acc["occ_cell"].tolist()),
    )

    fig, axes = plt.subplots(1, 3, figsize=(13.6, 5.9))
    ext = [V.X0, V.X0 + V.NX * V.RES, V.Z0, V.Z0 + V.NZ * V.RES]
    axes[0].imshow(V.rgb_from_states(fused, Wl), extent=ext, origin="lower", interpolation="nearest", aspect="equal")
    axes[0].set_title("A  camera + lidar map (survey end, 12-06)\n%d occupied, %d holes (red), %d unknown" % (
        cf["occupied"], cf["holes"], cf["unknown"]), fontsize=9.0, color=V.INK, loc="left")
    axes[1].imshow(V.rgb_from_states(lidar, Wl), extent=ext, origin="lower", interpolation="nearest", aspect="equal")
    axes[1].set_title("B  lidar-only map (flipped views, 12-07)\n%d occupied, %d holes (red), %d unknown" % (
        cl["occupied"], cl["holes"], cl["unknown"]), fontsize=9.0, color=V.INK, loc="left")
    img = np.ones(share.shape + (3,))
    img[np.isnan(share)] = np.array(to_rgb(V.NEUTRAL))
    img[(touched > 0) & (share < V.HIT_SHARE)] = np.array(to_rgb("#f4c7c3"))
    for lo, hi, col in ((V.HIT_SHARE, 0.5, V.RAMP[1]), (0.5, 0.8, V.RAMP[2]), (0.8, 1.01, V.RAMP[4])):
        img[(touched > 0) & (share >= lo) & (share < hi)] = np.array(to_rgb(col))
    axes[2].imshow(img, extent=ext, origin="lower", interpolation="nearest", aspect="auto")
    axes[2].set_xlim(*ext[:2]); axes[2].set_ylim(*ext[2:]); axes[2].set_aspect("equal")
    hz, hx = np.nonzero(holes)
    for z, x in zip(hz, hx):
        axes[2].add_patch(Rectangle((V.X0 + x * V.RES, V.Z0 + z * V.RES), V.RES, V.RES, fill=False, ec=V.CRIT, lw=0.7))
    axes[2].set_title("C  lidar: endpoint share of touched frames\nred outline: holes of B; median %.2f vs %.2f" % (
        med(share[holes]), med(share[occ])), fontsize=9.0, color=V.INK, loc="left")
    for ax in axes:
        for xv in (WALL_X0, WALL_X1):
            ax.axvline(xv, color=V.INK2, lw=0.8, ls=(0, (3, 2)))
        ax.set_xlabel("x in container frame (m); door at x = -0.745", fontsize=9, color=V.INK)
        ax.set_ylabel("z (m)", fontsize=9, color=V.INK)
        ax.tick_params(labelsize=8, colors=V.INK)
        for s in ax.spines.values():
            s.set_edgecolor(V.INK2)
    handles = [Patch(facecolor=V.INK, label="occupied"),
               Patch(facecolor="white", edgecolor=V.INK2, label="free"),
               Patch(facecolor=V.NEUTRAL, label="unknown / never touched"),
               Patch(facecolor=V.CRIT, label="hole: free, but wall here in >= 3 of 6 maps"),
               Patch(facecolor="#f4c7c3", label="C: endpoint in < 32% of touched frames"),
               Patch(facecolor=V.RAMP[1], label="C: 32-50%"),
               Patch(facecolor=V.RAMP[2], label="C: 50-80%"),
               Patch(facecolor=V.RAMP[4], label="C: >= 80%")]
    fig.legend(handles=handles, loc="lower center", ncol=8, fontsize=8, frameon=False, bbox_to_anchor=(0.5, 0.005),
               handlelength=1.2, columnspacing=1.0)
    fig.suptitle("The +y side wall's surface voxel layer (y 0.955-0.975 m, wall surface at 0.9697 m): %d voxels read 'free' in the "
                 "lidar-only map against %d with camera + lidar" % (cl["holes"], cf["holes"]), fontsize=10.5, color=V.INK, y=0.995)
    lh, lo = stats["lidar_hole_voxels"], stats["lidar_occupied_voxels"]
    fig.text(0.5, 0.125, "Lidar, %d frames, per voxel: holes get an endpoint in a median of %d of %d touched frames, occupied voxels in %d of %d. "
             "The store clamps a voxel's evidence at +3.51, so 9 crossed frames undo any number of earlier hits:"
             % (stats["frames"]["lidar"], lh["hit_frames_p10_p50_p90"][1], lh["touched_frames_p10_p50_p90"][1],
                lo["hit_frames_p10_p50_p90"][1], lo["touched_frames_p10_p50_p90"][1]), ha="center", fontsize=8.5, color=V.INK2)
    fig.text(0.5, 0.092, "the longest run of touched frames without an endpoint has a median of %d for holes against %d for occupied voxels. "
             "Camera + lidar: an occupied wall voxel gets an endpoint in every frame that touches it (%d of %d)."
             % (med(acc["lidar_maxrun"][holes]), med(acc["lidar_maxrun"][occ]),
                stats["camera_wall_voxels_marked_occupied"]["hit_frames_median"], stats["camera_wall_voxels_marked_occupied"]["touched_frames_median"]),
             ha="center", fontsize=8.5, color=V.INK2)
    fig.text(0.5, 0.059, "Wall exists between the dashed lines; counts cover that extent, z 0.59-1.95 m.", ha="center", fontsize=8, color=V.INK2)
    fig.subplots_adjust(left=0.05, right=0.99, top=0.875, bottom=0.30, wspace=0.2)
    png = os.path.join(V.HERE, "wall_holes_face.png")
    fig.savefig(png, dpi=140)
    bad = V.audit(fig)

    def probe(ax, z, x):
        return V.probe(fig, ax, png, V.X0 + (x + 0.5) * V.RES, V.Z0 + (z + 0.5) * V.RES)

    oz, ox = np.nonzero(occ)
    probes = dict(hole_B=probe(axes[1], hz[len(hz) // 2], hx[len(hz) // 2]),
                  occupied_B=probe(axes[1], oz[len(oz) // 2], ox[len(oz) // 2]),
                  occupied_A=probe(axes[0], oz[len(oz) // 2], ox[len(oz) // 2]),
                  low_share_C=probe(axes[2], np.nonzero((touched > 0) & (share < V.HIT_SHARE))[0][5], np.nonzero((touched > 0) & (share < V.HIT_SHARE))[1][5]))
    stats["pixel_probes_rgb_0_255"] = {k: [int(c) for c in v] for k, v in probes.items()}
    stats["audit_issues"] = bad
    stats["figure"] = os.path.basename(png)
    with open(os.path.join(V.HERE, "wall_holes_face.json"), "w") as f:
        json.dump(stats, f, indent=1)
    plt.close(fig)
    print(json.dumps({k: stats[k] for k in ("fused_map", "lidar_map", "lidar_hole_voxels", "lidar_occupied_voxels",
                                            "lidar_longest_run_of_touched_frames_without_a_hit", "camera_wall_voxels_marked_occupied",
                                            "camera_hole_voxels", "frame_by_frame_model", "pixel_probes_rgb_0_255", "audit_issues")}, indent=1))


if __name__ == "__main__":
    main()
