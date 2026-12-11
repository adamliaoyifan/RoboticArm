# OCC hysteresis fixed-input offline evaluation — 2026-12-11

- owner: codex / gpt-6
- baseline: `18e6ae511b66d55db59895d86c206d0294a9b690`
- WP-1 commit: `04ceaa43`
- environment: ROS Humble, `/usr/bin/python3` 3.10.12; every command sources `scripts/setup/env.sh`; no conda, no Gazebo
- evidence: `docs/status/evidence/fused_branch_eval/20261211_occ_hysteresis_ablation/`

## Decision

**Keep hysteresis disabled by default: `occupancy_free_threshold: 0.5`.**
The parameterized implementation is retained. H1/H2 leave two door-cell flips;
H3 eliminates them but all enabled candidates fail the real-bag spike/corridor
adoption gates. No candidate satisfies the required AND over all workloads.
This is an offline classification result, not a measured live success-rate claim.

WP-1 uses metadata-only lifecycle/world currentness at all four existing
prepare/view callbacks. Full native preparation certification, finalizer refresh
on lifecycle/static-world invalidation, frozen observations/start state, and
fresh full OCC plus C++ validation/admission before every execution segment are
preserved. `same_native_collision_content` remains unchanged for explicit/offline
content comparison. Normal sensor revisions no longer require full-grid equality.

## Inputs, method and fidelity

- Three-box: original map 2325 at sensor time 679.6 s is a common M0 initial
  snapshot. Replay 265 admitted warm-up frames, then all **127** retained review
  frames (709.9–724.8 s, revisions 2591–2717). The two scored refresh windows are
  `2616→2645` and `2647→2670`. Original archives are read-only. Each of 392 frames
  uses saved masked points, acquisition TF, and the product collector/apply path.
  Terminal points at container Z >=2.00 m retain free rays and do not add cargo
  hits, exactly as the original Store. Native hit/free key counts match receipts
  **392/392 for every model**. M0 reproduces sensor cells in snapshots 2616,
  2645, 2647 and 2670 with **0 state mismatches and 0 log-odds error**.
  Initial harness omission of the Store's 2.00 m terminal cap was detected by
  this audit; its failed log is retained as `three_box_missing_terminal_cap.log`.
  Only the corrected, receipt-exact replay supplies the result table.
- run03: original `grid10536.bin` plus **232** saved admitted frames, ending at
  `grid10768` (map1832→map1956). Historical hull is floor 0.53 / ceiling 2.01 m,
  resolution 0.02 m. Nominal box geometry is evaluation-only; measured occupied
  tops exclude structural/canonical-only sources. Matching tolerance and 475
  footprint columns reuse the existing dual-gating scorer. Two independent
  native replays per model must produce identical normalized state/odds/source
  SHA-256; timing and compressed-file metadata are excluded.
- Real bags: one offline capture per entire source bag in isolated ROS domains
  162/163. Frozen historical site TF and geometry (ceiling 2.01 m, resolution
  0.01 m) are retained; they are not replaced by deployment geometry. All four
  models consume exactly the same admitted masked point/TF sequence. jerk5:
  **1990 published clouds → 2121 admitted deskew slices**, 8 queue refusals,
  3 TF refusals. jerk6: **581 published clouds → 567 admitted slices**, no O
  receipt refusal. Missing captured admitted slices: **0** in both. Admission
  counts can differ from raw cloud counts because deskew emits motion slices.
  Each model must match all saved hit/free key counts (2121/2121 and 567/567).
  The peak is the first admitted stamp >=1796739947309658197 ns (about t=73.7 s).
  Captured inputs include upstream refusals; no lossless raw-to-map claim is made.
- Both real-bag runs keep IMU tier1, veil and ROR disabled, pullback=0.0 and
  cargo-support cap=2.00 m. This evaluation does not enable the operation atlas.
- One fixed replay per real-bag/model; no stochastic success-rate inference.
  Each stage freezes masks and median tops from its own M0. At least 20 observed
  columns per box ROI are required, otherwise that ROI/gate is `not_evaluated`.
  All reported stages meet this coverage rule. Hole/drop fraction is the
  unweighted mean of the three ROI fractions; drop is >5 cm below the M0 median.
  Spikes are >2 cm above it. All measured tops are at most the 2.00 m support cap.
  Corridor mask is M0 FREE columns eroded by 3 cells. Box-interior additions count
  M0 UNKNOWN→candidate OCCUPIED strictly below M0's top in those frozen ROIs.
- Enable only if door flips=0 and always OCCUPIED, run03 matching >=M0 (176),
  clearing <=15 and FREE, repeat hashes equal, and **every** real-bag stage has
  box-interior additions=0, holes no worse, spikes <=105% of M0 and no new corridor
  occupancy. This is an AND over the named fixed cases, not a reliability estimate.

## Door cell, run03 and clearing

| Model / free probability | Window flips | Always occupied in windows | Other-cell flips, 127 frames | Final cells different from M0 | run03 match /475 | +3.5 clearing frames | Repeated SHA equal |
|---|---:|---|---:|---:|---:|---:|---|
| M0 / 0.50 | 18 | False | 147 | 0 | 176 | 9 | True |
| H1 / 0.30 | 2 | False | 88 | 26 | 207 | 11 | True |
| H2 / 0.25 | 2 | False | 86 | 27 | 215 | 12 | True |
| H3 / 0.20 | 0 | True | 82 | 29 | 224 | 13 | True |

All clearing probes end FREE. The table's 18 flips are only the two requested
refresh windows; M0 has 20 across all 127 frames. Whole-grid odds are identical
between models; only classifications differ. Final-array differences compare the native sensor-grid replay; synthetic
cargo-only cells are not seeded as sensor hits.

![Target cell odds and classifications](evidence/fused_branch_eval/20261211_occ_hysteresis_ablation/door_cell_states.png)

## Real-bag results

| Workload/stage | Model | Hole/drop % | Spike columns | Under-box UNKNOWN→OCCUPIED | New corridor occupied columns |
|---|---|---:|---:|---:|---:|
| teleop_jerk5/peak | M0 | 22.2682 | 185 | 0 | 0 |
| teleop_jerk5/peak | H1 | 19.2816 | 202 | 0 | 31 |
| teleop_jerk5/peak | H2 | 19.0688 | 204 | 0 | 31 |
| teleop_jerk5/peak | H3 | 18.4211 | 210 | 0 | 52 |
| teleop_jerk5/end | M0 | 3.7128 | 11 | 0 | 0 |
| teleop_jerk5/end | H1 | 2.7403 | 13 | 0 | 10 |
| teleop_jerk5/end | H2 | 2.6740 | 13 | 0 | 10 |
| teleop_jerk5/end | H3 | 2.4474 | 16 | 0 | 15 |
| teleop_jerk6/end | M0 | 2.6595 | 9 | 0 | 0 |
| teleop_jerk6/end | H1 | 2.2124 | 14 | 0 | 6 |
| teleop_jerk6/end | H2 | 2.1303 | 15 | 0 | 6 |
| teleop_jerk6/end | H3 | 1.9661 | 15 | 0 | 11 |

Gate details and all per-ROI sample counts are machine-readable in
`decision.json` and each bag's `ablation.json`. H3's jerk6 spikes increase from
9 to 15 (+66.7%), and it adds 11 occupied corridor columns. Improved surface
coverage therefore does not justify default adoption. Retaining older occupied
states reduces flicker but can also retain stale obstacle/noise evidence.

## Implementation and checkpoint contract

`OccupancyModelConfig::occupancy_free_threshold` is optional. Omitted/equal upper
threshold disables hysteresis. A disabled dedicated YAML scalar line is removed
before computing the legacy byte-based digest; no other config bytes change.
Enabled values remain in the digest. The ROS override is
`lidar_occupancy_free_threshold`; absent overrides follow the effective occupied
threshold when the file policy is disabled. Unreachable lower thresholds below
`clamping_min` are rejected to prevent locked occupancy.

UNKNOWN/FREE uses the upper threshold. OCCUPIED holds until odds <= the lower
threshold. OcTree's float alone cannot encode history in the band. The grid keeps
only occupied finest keys in that band; mutations carry authoritative old/new
states into Store/Block. Enabled checkpoint bytes contain a versioned threshold
and band-key envelope around the full-probability tree. Restore checks policy and
band validity and rebuilds Blocks through the retained state. Old plain checkpoints
are accepted with disabled hysteresis; enabled restore refuses ambiguous missing
state. Disabled tree bytes and model behavior remain compatible.

CTest covers disabled equivalence, digest neutrality, UNKNOWN/FREE/OCCUPIED
transitions, resistance to misses, ordinary/saturated clearing, Store/Block updates,
checkpoint continuation, and policy mismatch refusal. Four Python/native CLI
configuration identity tests also pass. The source replay harness was renamed for
explicit coordinate-vs-size semantics after recording; rebuilt shared-library
SHA-256 remained byte-identical (`native_artifact_sha256.txt`).

## Build, tests and baseline failures

| Verification | Measured outcome |
|---|---|
| WP-1 focused source suites, before WP-2 digest additions | 594 passed, 0 failed |
| Installed WP-1 + four native digest cases | **598 passed, 0 failed**, 1 JUnit warning |
| Broad mapping/planning + G suite | 3494 passed, **22 failed**, 365 skipped; 157 subtests |
| WP-1 failure baseline controls at 18e6ae51 | **22/22 reproduced** (20 non-ROS + 2 ROS) |
| build-lidar-p0 observer all CTest | **17/21 passed**; 4 existing missing-fixture failures |
| Observer failure baseline controls | **4/4 reproduced** from rebuilt baseline native targets / baseline Python tests |
| build-lidar-p0 perception all CTest | C++ frontend passes; pytest: 2603 passed, **22 failed**, 51 skipped; CTest **1/2 passed** |
| Perception failure baseline controls | 21/22 fail on baseline; remaining callback case passes alone on both baseline/current |
| Production build | `passed=true`, 32.70 s, `changed_inputs=[]` |
| Production installed file checks | **381/381**, `failures=[]` |

**The requested global 100% CTest gate is not met.** Per the user's subsequent
instruction, existing failures are listed separately and unrelated files are not
repaired. Observer blockers reference absent
`docs/status/evidence/occ_o6_o7_20261029/run01/fixtures/`. Perception failures include
absent historical evidence, frozen oracle digest assertions, legacy launch/sensor
assertions, release timestamps and an installed chain test. One optional-callback
logging assertion fails in the combined suite but passes isolated in both revisions;
its combined-suite cause remains `not_evaluated`. Full node IDs and controls are in
`baseline_failures.json`, original JUnit/XML and CTest logs. No blanket green claim.

The production build predates the final report commit but records exact package
source hashes and no changed build inputs. The final report/tools/AGENTS coordinate
row do not change installed package bytes. `installed_pytest.py` preimports all four
packages from `install/` and records their paths before pytest collection, preventing
source-pinning conftests from silently substituting source packages.

## Coverage limits and evidence paths

- `not_evaluated`: live Gazebo three-box retest, hardware operation execution,
  live latency / success-rate effect, and performance of enabled hysteresis.
- `not_evaluated`: frames rejected upstream in offline bag capture and absent
  historical fixture-dependent CTests. The fixed admitted-input classification
  comparisons themselves are fully evaluated.
- `not_evaluated`: reproducing the optional callback logging failure's cause in a
  minimal combined-suite fixture. Both isolated controls pass; unrelated code unchanged.
- Historical run03/real-bag hulls remain at 2.01 m. Only the 2026-12-11 three-box
  archive uses 2.117 m. No mixed-frame/changed-ceiling reinterpretation is performed.
- Default sensor switches, support cap and disabled atlas are unchanged.
  `OPEN.md` SHA-256 matches the initial-state record; pre-existing untracked inputs
  were read-only. No Gazebo process was started.

Reproduction entry point:
`docs/status/evidence/fused_branch_eval/20261211_occ_hysteresis_ablation/replay.sh`.
It compiles the current native harness and replays frozen inputs without ROS/Gazebo.
The real-bag capture tool launches only observer/self-mask/RSP in an isolated domain,
uses a new output directory, preserves admitted transformed clouds, and tears down
only its owned processes. It must not overwrite the scored capture.

Key artifacts (workspace-relative):

- `docs/status/evidence/fused_branch_eval/20261211_occ_hysteresis_ablation/three_box.json`
- `docs/status/evidence/fused_branch_eval/20261211_occ_hysteresis_ablation/run03.json`
- `docs/status/evidence/fused_branch_eval/20261211_occ_hysteresis_ablation/saturated_clear.json`
- `docs/status/evidence/fused_branch_eval/20261211_occ_hysteresis_ablation/teleop_jerk5/ablation.json`
- `docs/status/evidence/fused_branch_eval/20261211_occ_hysteresis_ablation/teleop_jerk6/ablation.json`
- `docs/status/evidence/fused_branch_eval/20261211_occ_hysteresis_ablation/decision.json`
- `docs/status/evidence/fused_branch_eval/20261211_occ_hysteresis_ablation/input_manifest.json`
- `docs/status/evidence/fused_branch_eval/20261211_occ_hysteresis_ablation/baseline_failures.json`
- `docs/status/evidence/fused_branch_eval/20261211_occ_hysteresis_ablation/installed_pytest.log`
- `docs/status/evidence/production_build/20261211_prepare_lifecycle_and_occ_hysteresis/manifest.json`
- `docs/status/evidence/production_build/20261211_prepare_lifecycle_and_occ_hysteresis/check_install.json`
