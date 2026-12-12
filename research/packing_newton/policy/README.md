# N2 observed placement comparison

N2 tests one finite pool of eight poses under canonical search. It changes only
`placement_policy` between `legacy` and `priority`. Placement support, release
clearance and ranking stay with the installed Humble owners. The independent
wheel runs the no-registered-cargo nominal volume check in NumPy and Warp.
The last Humble command is required for full decision parity.

## Run

Use separate shells for Humble and the [isolated N1 installation](../runtime/README.md).
Set `E` in both shells to a fresh absolute directory under the primary workspace's
`docs/status/evidence/newton_policy/N2/<full revision>/`. Use the same source
revision and rebuild the wheel with `runtime/`, `policy/`, `physics/` and `sensors/` present.
Run the following from the workspace root in the Humble shell. A single
worker runs the original predicate in the current process.

```bash
source scripts/setup/env.sh
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
/usr/bin/python3 -m pytest -q -p no:cacheprovider --disable-warnings --tb=short \
    scripts/production/test_packing_n2.py
/usr/bin/python3 scripts/production/packing_policy_reference.py \
    --manifest research/packing_newton/policy/n2.json --workers 1 --out "$E/reference"
```

In the isolated shell, use `V` for the Python 3.12 environment and `D/src`
for the staged installation sources from the N1 instructions.

```bash
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
"$V/bin/python" -I -m pytest -q -p no:cacheprovider --disable-warnings --tb=short \
    "$D/src/policy/tests/test_packing_n2_geometry.py"
"$V/bin/packing-newton" verify N2 --manifest "$E/reference/input.json" --out "$E/live"
```

Return to the Humble shell. Use the original bound input manifest.

```bash
/usr/bin/python3 scripts/production/packing_policy_reference.py \
    --manifest "$E/reference/input.json" --replay "$E/live" --out "$E/replay"
```

All three `result.json` files must have `passed=true`. A nominal mismatch
exits nonzero with the first group and candidate per policy and backend.
The final check requires matching geometry arrays and exact, independently
recomputed decisions, including coordinates, scores and complete order.
Each policy must have groups with placements and groups with none. Check
`replay/result.json` for these counts. Keep the original directory for
failure diagnosis and use a fresh output directory for each replay.

## Inputs and ownership

The schedule in [n2.json](n2.json) translates each of the five C1 T controls
and five additional controls through 64 offsets. A translation moves both
observation and pose pool by integer cells. Cropped edges stay unknown.
Tuning uses the two disjoint offsets in the schedule. Positions and voxel
origin are container absolute. The T fixture uses an identity world transform.
The centered synthetic attachment follows the installed planar padding policy.

Slot `c0` covers exactly 30 cells at the measured upper level. The three
threshold controls give 17, 18 and 19 supporting cells at the production 60%
threshold. The one-sided control has 10 contacts. Production rejects it on
area before the polygon check. A separate unit test checks the clipped contact
polygon. Structural source 3 blocks the nominal volume and provides no support.
Slot `c6` tests release clearance beside the plateau.

1. Humble constructs native observer snapshots with no registered cargo. It
   sends all eight poses through `BoundPlacementAdmission` per shared pool.
   It calls the nominal `KnownFreeVolume` separately for all positions so early
   rejections cannot change the amount of geometry work.
2. `geometry.npz` contains only uint8 states and active masks in world, Z, Y,
   X order plus int32 half-open XYZ first and stop bounds. CPU and GPU receive
   these arrays without fixture names, policy, expected outcomes or hidden
   state. The GPU uploads the pool once, then transfers indices and decisions.
   Codes 0, 1, 2 and 3 mean free, unknown, occupied and unverified. Inactive
   cells count as unknown. Unknown takes precedence over occupied.
3. Each backend is compared with the detached `expected.npy`. Only identical
   CPU, GPU and production codes can enter the shared downstream replay.
   The replay replaces only the nominal call. The owner still checks oriented
   release geometry. Legacy uses `FrontierRanking.solution_key` and the
   production hull boundary count. Priority uses `PriorityRanking.evaluate`.
   Both use `layout_order` with stable candidate IDs and zero motion cost.
4. `decisions.json.gz` records each pool's source, survivors per stage, first
   rejections, accepted scores, first choice and order. `times.json.gz`
   records monotonic timings for each shared observation. The first ten
   decisions are repeated after changing hidden old-box and future-box inputs.
   The allowlist passes only the observation and current pose domain.
   `hidden_controls.json` records the changes separately.

For group index `i`, inspect `reference/admission/<i // 2>/branches.jsonl`
and use its `replay_sha256` with `scripts/production/replay_placement_admission.py`.
The two policy rows share the same production admission trace. Each file
set includes the recorded snapshot and exact attachment inputs.

The experiment omits production candidate generation, the Prepare service,
IK, trajectory certification and execution. Timing the parity commands gives
no GPU speedup claim. Use the separate PB campaign before assessing throughput.
