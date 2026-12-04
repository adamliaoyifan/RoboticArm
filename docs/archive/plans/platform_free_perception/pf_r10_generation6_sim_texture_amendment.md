# PF-R10 generation 6 -- sim-texture acceptance amendment

Date: 2026-09-14
Parent: `PFH-REMEDIATION-20260904`
Subtask: `PF-R10`
Supersedes: generation 5 at plan revision `5670b39fe6a6a6ec34e90ac3d7c21cf73061ccfc`
Base revision: `88ae2db`
Owner: `cursor/grok-4.6`

## Decision and evidence correction

Do not attribute the `cargo_conf_0p2` misses to luggage extending outside the
camera image. The saved overlays show the failed trial 3 carryon bbox
`[170,105,419,297]` and failed trial 5 large bbox `[92,45,494,405]` fully
inside 640x480. Trial 2 large `[160,99,537,354]` passes at confidence 0.683,
23190 cargo points, and first FULL_3D in about 1.0 s. Size and field of view do
not explain the two misses.

The two failures in this run are flat-shaded, untextured mesh x yaw detection
misses: the GT-matching suitcase proposals score 0.070 and 0.107, below the
0.2 cargo floor. This simulation-only observability defect may be waived for a
development integration gate under the exact classification below. It is not
permission to lower production thresholds or waive hardware validation.

Keep these separate:

- spawn flip is a simulation-infrastructure defect seen historically but not
  in this run; it invalidates a trial and requires a replacement trial;
- right-edge cabinet false positives plus `predicate_unavailable` fail-open are
  a latent production-safety defect and remain a hard failure;
- geometry explosions and resource/lifecycle failures remain hard failures;
- threshold variance is diagnostic evidence supporting the sim-texture class,
  not a general low-confidence waiver.

## Scope

1. Add an eval-only `SIM_TEXTURE_LOW_CONFIDENCE` classification. It must not
   change online messages, production confidence floors, or consume GT online.
2. Make edge-strip cargo fail closed when the workspace predicate is
   unavailable. A compact valid in-workspace suitcase must remain accepted.
3. Report spawn flips separately as invalid infrastructure trials and collect
   replacements; do not count them as either perception passes or texture
   waivers.
4. Re-run PF-R10 C1-C3 on one committed, `dirty=0` revision with exclusive sim
   teardown and the failure dumps below.

## Acceptance

### C1-G6 trial-level simulation gate

Run `gate4_short6` three consecutive times on one committed revision,
`dirty=0`, one `/clock` publisher, no competing GPU workload, six requested
trials per run, sequence `carryon,standard,large` repeated twice.

Each run passes only when all of the following hold:

- at least 4 of 6 scored trials pass normally and the normal-pass set contains
  at least one carryon, one standard, and one large;
- every normal-pass trial has `t_first_valid <= 1.4 s` and
  `t_first_full3d <= 1.4 s`;
- over normal-pass settled frames: `active_output_hz >= 4.0`, FULL_3D rate
  `>= 0.95`, `false_measured_height == 0`, top-z P95/max `<= 0.015/0.025 m`,
  support-z P95/max `<= 0.015/0.025 m`, height P95/max `<= 0.025/0.040 m`,
  XY P95 `<= 0.030 m`, and width/depth P95 `<= 0.050 m`;
- no accepted detection or cargo cloud belongs to a cabinet/pedestal/robot
  edge false positive; `predicate_unavailable` may not authorize an edge strip;
- `spawn_failures == 0` in scored trials. A physical flip is saved, marked
  infrastructure-invalid, and replaced before the six-trial run is scored;
- no geometry blow-up, stale-instance acceptance, clock/GPU contamination,
  crash, missing dump, or unexplained `DETECT_NO_CLOUD` occurs.

At most 2 of 6 trials per run may be excluded from the old aggregate
`top_surface_rate` / `failed == 0` requirements only as
`SIM_TEXTURE_LOW_CONFIDENCE`. Every waived trial must satisfy **all** of:

1. `visual_kind=mesh` and the GT-projected bbox is wholly inside the 640x480
   image (`x1 >= 0`, `y1 >= 0`, `x2 <= 640`, `y2 <= 480`);
2. a YOLO cargo proposal matches the projected GT bbox with IoU `>= 0.50`, but
   its confidence is below `cargo_min_confidence=0.20`;
3. the raw, unsegmented depth replay recovers the spawned box and satisfies the
   same top/size geometry error limits, proving the miss precedes geometry;
4. the accepted online cargo count and cargo cloud for that trial are zero;
5. no edge-strip or other false candidate is accepted as cargo;
6. the dump contains color, overlay with all proposals/confidences, depth,
   masks, TF, raw and filtered clouds, GT reference, bbox/IoU calculation,
   per-stage reasons, and replay result.

The run-level frame-weighted `top_surface_rate` is still reported as a
diagnostic but is no longer the pass/fail aggregate when classified texture
waivers are present. Any miss failing one of the six conditions above remains
a normal C1 failure. Three consecutive qualifying runs are still required.

### C2 resource and lifecycle gate

C2 is not waived by the texture amendment. Preserve the generation-5 limits:

- accepted semantic geometry output `>= 4 Hz` on the accepted GPU profile;
- every bounded buffer peak within configured maxlen and pending-work Q4 mean
  `<= 0.5 x maxlen`;
- executor-lag Q4 mean `<= 0.20 s` and `<= 1.25 x` Q1 mean;
- workload-adjusted RSS coefficient `beta <= 2 MiB/min` for every online
  perception node, with at least two scored occurrences and ten RSS samples
  per occurrence for every luggage size;
- residual process count exactly zero after `scripts/stop_sim.sh` and orphan
  bridge cleanup.

Texture-waived trials do not provide accepted-node workload samples. Extend
the labelled C2 sampling window, without rescoring C1, until every size meets
the occurrence/sample minimum. Report all raw RSS statistics and the adjusted
fit. A C2 miss remains open and cannot be relabelled as a texture failure.

### C3 provenance

Evidence must record the exact commit, `dirty=0`, launch parameters, one-clock
preflight, teardown result, six trial identities, normal/waived/invalid class,
and pointers to every failure bundle. All capture-health checks must pass.

## Required tests

- Unit fixtures: fully in-frame low-confidence GT match classifies as
  `SIM_TEXTURE_LOW_CONFIDENCE`; clipped/no-match/raw-depth-geometry-fail cases
  do not.
- Unit fixtures: `predicate_unavailable` rejects an edge strip; available
  predicate accepts a legitimate edge-clipped suitcase; compact valid cargo is
  unchanged.
- Unit fixtures: spawn flip is infrastructure-invalid and forces replacement,
  never pass or texture waiver.
- Existing semantic segmenter, PF-R8 acceptance, Gate-4 scoring/dump, PF-G6S
  RSS, and affected replay suites pass.
- Three consecutive clean `gate4_short6` runs plus extended labelled C2 as
  specified above.

## Dump matrix

| Boundary | Always-on trace | Trigger | Triggered payload | Window | Inspection |
|---|---|---|---|---|---|
| spawn/GT reference | pose, size, twist, bbox, case ID | flip or spawn error | pose/twist history, model state, RGB/depth | spawn through settle | pose/overlay review |
| YOLO proposals | all boxes, class, confidence, workspace decision | no accepted cargo or edge accepted | color, overlay, projected GT bbox, IoU table | early/mid/late trial snapshots | proposal JSON + PNG |
| mask/filter join | stamps, generations, counts, reason codes | empty cargo or mismatch | masks, depth, TF, raw/filtered/cargo clouds | bounded pre/post failure window | dump replay |
| geometry | support/top/PCA result and errors | invalid or limit breach | RANSAC/PCA replay inputs and candidates | failing case snapshots | `pca_replay.json` |
| resource/lifecycle | rates, lag, buffers, RSS, PIDs, clocks | C2 breach or contamination | labelled samples, process/GPU snapshot, teardown logs | whole scored interval for trends | PF-G6S summary |

Every dump writes a manifest with case/stage, revision, configuration,
artifacts, capture completeness, and replay status before teardown.

## Next-development boundary

PF-R10 may close only after C1-G6, C2, and C3 pass. Closing it unblocks the
existing PF-R7 generation-2 end-to-end audit. Hardware release remains blocked
until the edge fail-open regression is fixed and the already parked D455
hardware validation is run; sim texture waivers do not count as hardware
evidence.
