# F06B private scene study

Bind one StudySceneProvider to a validated observer snapshot, its owner and the
measured box height. Call build for initial capture and refresh, then phases for
the predicted pick, carry and retreat. Reuse the same instance for revalidation.
A changed source or owner invalidates that instance permanently. Request owners
must serialize calls to their own instance. Do not share a provider across
requests. The provider is opt-in and has no scene writer or production launch flag.

Each build keys the original world, ACM, model, transform, margins and joint state.
An equal capture returns immutable scene bytes. New joint samples replace the joint
message and recompute the canonical scene hash without partitioning the map again.
This is a different operation from an identical-key cache hit. A changed world
invalidates both the base and payload. Published cargo retains the exact native
composition path. A pickup ID already present in the source world requires explicit
ownership. Replacing a generated volume obstacle is forbidden.

The producer compares its partition and blocked-mask digest against a reconstruction
from the pinned volume. The live test separately rasterizes the emitted CDR and
checks each affected G6 window and every payload scene. The shifted settled pose is
a test stimulus for the overlay. It is not a proposed placement or trajectory.

## Verification

Use a clean candidate and direct parent with independent Release installations
as specified by G7 VERIFICATION.md. See that plan for the R1948 archive layout.
Run from the candidate root. Tests use no network, controller or running ROS graph.

```bash
set -eo pipefail
export PROOT="$HOME/g7-parent"
export G7_PLAN="$HOME/RoboticArm-master/docs/plans/2026-12-16_g10_planes_g7"
out="$HOME/RoboticArm-master/docs/status/evidence/g10-planes-g7/f06b/$(git rev-parse HEAD)/$(date +%Y%m%d-%H%M%S)"
mkdir -p "$out"
for phase in unit live perf rollback; do
  bash scripts/g10_planes/f06b/verify.sh --phase "$phase" --parent "$(git -C "$PROOT" rev-parse HEAD)" --out "$out/$phase"
done
```

Run a phase's replay.sh to repeat it in a fresh directory. Inspect
live/candidate/{A,B}/events.json and payload.json, plus the two lost-window CSVs.
The worker sees only input archives. G6 output references are read by the scorer.
An unexpected map revision must terminate the provider. The ordinary native path
must still reject the oversized map on both commits.

Performance uses separate A and B processes on CPU 2 and 3, one warm-up and five
alternating pairs. Cold time includes pinning and the map audit. The identical-key
measurement uses an independently decoded baseline and excludes fixture loading.
Limits are 12 s and 250 ms respectively. The default small scene runs 30 builds
per round. Its P95 and peak worker RSS ratios must be at most 1.10 and 1.15.
The process metric cannot certify a cgroup peak on kernels lacking memory.peak.
