# 2026-12-06 -- Five-box mixed closed loop: exit-lift replay and open-problem summary

- role: eng
- agent: claude
- model: glm-5.4
- cli: claude-code
- status: done

## Summary

Diagnosis only, no product code change (branch HEAD `b07e97e0`, master `f9370ad9` untouched).
Replaying the 85 recorded box-4 stacking requests with only the exit waypoint lowered to the
entry height passes the unmodified local phase for 75 (0/85 as recorded), and the carry leg of
those 75 connects offline through the product aperture router for 68. Root-caused the far-side
unknown band as the shadow of the aperture's +y jamb from the single startup view, confirmed that
lidar integration code is on master but the production profile selects `rgbd` (Diagnostic 52),
and mapped the serial, budget-ungraded carry connection. All twelve open problems, their evidence
status and the pending decisions are consolidated in one document. Two implementation plans for
the exit lift (Python fallback; adaptive stop inside the native checker) were presented and both
rejected by the user, who asked for roof-adaptive behaviour and redirected to these
investigations; no plan is approved.

Follow-up on the user's recollection that the unknown band had been handled before: it had.
Entry survey v2 plus `rgbd_lidar` ran in all 110 runs from 11-25 to 12-01 (unknown about
10.5k, boxes placed, several passes); from 12-02 every campaign, including the 12-03 5/5
recipe and this one, passed `rgbd` only without the survey, and the reason is not written
down where I looked. The earlier "three ways forward" in the summary document omitted this
mechanism and has been corrected.

Correction made while answering "what is still wrong with rgbd_lidar": the 12-01 problems
list (B7) and my first write-up attributed the only lidar-without-survey run (12-01
prefill01, box 1 failed) to a "phantom floor band" of 3,754 cells. Decoding the recorded
ReadCells pages with the product's voxel layout shows those cells are the real +y wall
above the chamfer (2,809), the chamfer top rows, the +x wall post and the aperture jamb;
only 120 cells are below 0.71 m and the bottom layer holds 3 post cells. The cause of that
failure is undetermined and there is no RGB-D-only control at the same revision, so "lidar
alone is harmful" is withdrawn. First maps read with one decoder: RGB-D only 106,000
unknown / 3,144 all-free columns; lidar without survey 49,108 / 4,197; lidar plus survey v2
10,786 / 6,802 (matches the evidence tool). The residual ~10.8k sits above 0.89 m: a
wedge-shaped strip along the -x wall on the +y side (4,704) and the last 2-3 rows against
the +y wall (5,165); only 917 cells below 0.89 m. Open lidar problems are tabulated in the
summary document (floor-return false support unfixed; settled-arm gating; 6% QUEUE_FULL;
residual unknown; placed-box top erosion unattributed; real-hardware record not checked).

Three follow-up questions (how a cell becomes occupied; whether lidar can integrate while the
arm moves; why frames are dropped and whether the lidar needs downsampling) were answered from
the observer code and the campaign02 recording, with no product change. The grid's lower plane
is the floor surface with a 1e-9 m tolerance, and OctoMap's binary Bayes update (hit +0.847,
miss -0.405, occupied above 0, one vote per cell per frame) makes a single hit sufficient.
Floor returns now land about 1.0 mm below the plane (8,178 of 8,266 points in 48 frames), so
the Diagnostic-52 cell does not form under the current renderer; that was never formally
re-verified, and my earlier statements "still 0.34 mm above the floor after the fix" and
"RGB-D misses would out-vote the lidar" were wrong and are corrected in the document. The
simulated gpu_lidar frame is an undistorted snapshot: 141 frames the settled gate rejected
(sensor speed median 0.26 m/s) show the same floor-plane sharpness as 73 admitted frames
(z interquartile range 0.007 vs 0.006 mm after transform at the frame stamp), so in simulation
the gate is not needed for geometry; on hardware per-point de-skew is required. Frame drops
come from one integration thread at roughly 0.95 utilization (depth 15 Hz x 56.5 ms median,
lidar 10 Hz x 13.2 ms, queues of 2). Lidar points are already about one per 2 cm voxel
(97.5% distinct), so lidar downsampling has nothing to give; discretizing depth endpoints by
voxel would leave 19.8% of the rays, which is an existing but semantically non-neutral switch.

The user then set three points. (1) The lidar extrinsics are calibrated: the "structure
calibration" discussed earlier is not an extrinsic; it measures the residual band of returns on
the floor plane so the observer can label them as structure without a fixed tolerance. The rule
that actually protects the map is that the descriptor's floor plane sits a few millimetres above
the physical floor so floor returns land outside the grid; in simulation that gap is 1 mm
(0.53 against a mesh top of 0.529007), and on hardware one startup check is enough to measure
it. (2) De-skew: not needed in simulation (the frame is a snapshot); needed on hardware for
integration in motion (speed times 100 ms, 26-33 mm at the speeds measured in the recording).
Recommended method is per-point pose interpolation from the arm's joint states using the
driver's per-point offset_time; prerequisites are per-point timestamps in the deployed message
(the site launch uses xfer_format 0), lidar-to-controller clock alignment (PTPv2 supported, not
set in the config example) and joint states at 100 Hz (about 98 Hz recorded). Validation has to
use a hardware recording, since de-skew is a no-op in simulation. (3) The user decided the map
update follows the lidar at 10 Hz. With one lidar frame plus the latest depth frame per tick the
cost is about 70 ms per tick (utilization about 0.70); with depth endpoint discretization about
32 ms, or with depth every other tick about 41 ms. It needs only a keep-latest, one-depth-per-
tick admission in front of the observer. No code was changed; the decisions are recorded under
pending decisions in the summary document.

## Pointers

- `docs/status/FIVE_BOX_MIXED_OPEN_PROBLEMS_20261206.md`
- `docs/status/FIVE_BOX_MIXED_CLOSED_LOOP_20261204.md`
- `docs/status/evidence/five_box_mixed_closed_loop/20261205/n5_declared_06/`
- `docs/status/evidence/five_box_mixed_closed_loop/20261205/analysis/box4_route_search/`
- `docs/agents/archive/eng/2026-11-12_2345_three-box-observed-g2.md`
- `docs/status/evidence/search_budget_campaign/20261201/PROBLEMS_20261201.md` (B7)
- commits `5d51f2be`, `b07e97e0` (docs only)
