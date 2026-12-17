# G10 F06A selected-plane study

For the G7 test branch, use the [standalone R1948 replay](../README.md). The steps below target the original F06A development commit.

Run this offline on the Orin with a clean Humble Release install of the candidate and
a separate G6 installation at b37fff01153fa7999a36f2cd0f5119a102d174c2.
Use the build block in the G6 v3 verification plan for each worktree. The archive
paths follow the same host layout as F05A. The worker mounts the checkpoint, two
frame CDRs, geometry, the paired column measurements and planar padding. Historical
candidate tables are only available to the scorer outside the worker.

```bash
set -eo pipefail
export PROOT="$HOME/g7-parent"
export G7_PLAN="$HOME/RoboticArm-master/docs/plans/2026-12-16_g10_planes_g7"
out="$HOME/RoboticArm-master/docs/status/evidence/g10-planes-g7/f06a/$(git rev-parse HEAD)/$(date +%Y%m%d-%H%M%S)"
mkdir -p "$out"
for phase in unit live perf rollback; do
  bash scripts/g10_planes/f06a/verify.sh --phase "$phase" --parent "$(git -C "$PROOT" rev-parse HEAD)" --out "$out/$phase"
done
```

The live phase restores R1948 offline, with no nodes or hardware. Inspect
`live/candidate/comparison.csv`, the per-case window tables, rank JSON and voxel deltas.
A and B are independent measurements. Each pair of opposite headings shares footprint
geometry. Neither approach clearance nor a positive margin certifies a trajectory.

## Public read-only API

`select_plane(surface, plane_id)` binds the current measured mask and observer source.
Call `study_plane(snapshot, selection, dimensions, padding_m=padding)` from
`luggage_planning.placement_prior.plane_study` with the measured width, depth and
height in metres and the configured single-sided padding. Results are in container
coordinates. Window centres are settled box centres. Both directed headings are in
degrees. A maximum of eight windows is shortlisted by default. Each feasible base
angle gets one slot when the limit permits. The full list is retained.

At 10 mm resolution, the modal top height defines the ±10 mm band. The upper
edge is the fixed bottom. Coverage uses clipped measured cells plus F03B's bounded
four-connected holes. Only measured cells contribute to the signed centre margin.
Unknown/occupied body cells, upper clearance, the container hull and the padded
release-to-approach interval remain independent constraints. The callback reports
the first failure. Empty downstream fields mean the stage was not reached.
Production verdicts are for the original nominal admission predicate at the
fixed pose. These results never grant execution or replace production slots.

## P3 sensitivity

The offline worker holds the original measured support masks constant. It changes
only occupied cells in [770, 980) mm above the floor in an in-memory copy. The
paired26 case uses columns where both static depth and later lidar measured
750–770 mm. The stress47 case assumes all 47 previously identified columns in
the two horizontal test footprints have no high obstacle. Both are counterfactuals.
No new support, observer checkpoint or execution input is exported. P1 is an
independent measurement on the original map before any first placement.

## Checks

Unit covers the study and existing geometry invariants. Live independently scores
all footprints and the R1948 P3 reference rows. Perf times the unchanged native
query in five alternating pairs, then each selected plane separately per round.
The two cases run in separate processes pinned to cores 2 and 3. The study P95
limit is 10 seconds per case per plane. Default P95 ratio must be ≤1.10 and peak
RSS ratio ≤1.15. This kernel lacks cgroup memory.peak. Worker ru_maxrss is a
process-level diagnostic, so group peak qualification remains unevaluated.
Rollback compares every original directed verdict after decompression.
Use the phase's replay.sh to rerun in a fresh output directory.
