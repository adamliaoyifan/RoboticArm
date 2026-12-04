# PF-R7 generation 4 steady-window acceptance

Date: 2026-09-15

Parent: `PFH-REMEDIATION-20260904`

Subtask: `PF-R7`

Supersedes: PF-R7 generation 3 acceptance only. Generation 3 remains a
scored failure and is not promoted by offline replay. PF-R1 through PF-R10
results remain unchanged.

## Decision and objective

Generation 4 keeps the generation-3 conditional geometry question, thresholds,
workload, attempt classes, budgets and failure-evidence contract, but replaces
the under-specified fixed-frame warmup with an observable readiness boundary
and a fixed ROS-time steady-state interval.

The generation-3 `carryon_00` failure is a scoring-window definition defect,
not evidence that production paired a `measure` cargo cloud with a different-
stamp raw-depth cloud. Its 160 owned post-drain rows contain 15 `hold_track`
rows, four support-window fill rows, 140 `FULL_3D` rows and one later isolated
support miss. `measure + DETECT_SUPPORT_STAMP_MISMATCH` is zero. Generation 4
must not change production support behavior, the `0.95` valid-rate thresholds,
the production proposal confidence floor `0.20`, or any geometry threshold.

Generation 4 answers:

> After a production-accepted proposal has yielded a same-instance,
> same-generation, exact-stamp measurement stream and the configured support
> history has become ready, does the production geometry path sustain its
> accuracy, safety, output-rate and resource contract for a fixed eight ROS
> seconds?

## Immutable anchors

- Production acceptance anchor:
  `60dafb7deee50a6f3a76d48076b743bf3e3e1bc8`.
- Generation-3 H1 scoring/evidence implementation:
  `93a9a479b20f043da886d79ffa910bac222154a4`.
- Spawn-parameter timeout repair:
  `86e36c8c869b8960297368fdd9cc97f5e61e6d6b`.
- Diagnostic evidence:
  `docs/status/evidence/platform_free_height/2026-09-15_pfr7_g3/eval_86e36c8c869b/`.
- Accepted proposal confidence floor: `0.20`.
- Conditional valid-top and `FULL_3D` rate floors: `0.95` each.
- Support stability configuration: `window=5`, maximum Z spread `0.015 m`.

The tested revision must be one clean commit descendant of `60dafb7` that
contains the required evaluator, tests and eval-only fixture controls. The
tested worktree and the overlay source must both report
`git status --porcelain --untracked-files=all` empty, and the overlay must be
built from the same exact commit. A detached `60dafb7` overlay plus an
uncommitted spawner patch is not acceptable. D555, Livox, scheduler, site
runtime and unrelated planning changes are outside this task.

## Exact steady-window definition

### Proposal and ownership boundary

`t_proposal` is the ROS stamp of the first production-accepted proposal that
matches the separately recorded GT box. GT is evaluator reference only and
must not feed any online node. Every row considered below must match the
expected `instance_id` and `generation`; a row admitted to scoring or consumer
fusion with another identity is an immediate `eligible_fail`.

The existing post-spawn `0.4 s` ROS-stamp drain remains diagnostic quarantine.
It is not the rate-window start. Drained rows, proposal-to-readiness rows and
their reasons must be retained but do not enter a generation-4 rate numerator
or denominator.

### Support-ready boundary

A support sample is readiness-eligible only when all of these are true on the
same emitted row:

- expected `instance_id` and `generation` match;
- `pca_source=measure`;
- cargo and raw-depth inputs have the exact same acquisition stamp;
- geometry status is settled, top is valid, and the local support candidate is
  accepted into `SupportStabilityFilter` history; and
- the history contains only the current platform/epoch state.

The evaluator must persist, per row, `support_sample_admitted`,
`support_window_count`, `support_window_size`, and the instance/generation that
owns that history. These are read-only diagnostics; adding them must not alter
the production filter decision.

`t_steady` is the ROS stamp of the first readiness-eligible row for which
`support_window_count == support_window_size == 5`. This definition is
independent of whether that row is classified `FULL_3D`; the success category
must not choose its own denominator. Non-admitted rows do not increment the
count. A positive motion/reset event clears the count exactly as production
clears its support history.

Readiness must occur no later than `t_proposal + 1.4 s`. First valid top and
first `FULL_3D` must also each occur no later than `t_proposal + 1.4 s`.
Missing any of these three latency bars is an `eligible_fail`, not an exclusion.

### Fixed duration and denominator

The steady interval is the half-open ROS-time range
`[t_steady, t_steady + 8.000 s)`. The driver must continue until simulation
`/clock` reaches the interval end; its wall-time watchdog is `12 s` after
`t_proposal`, and the existing `5 s` no-progress watchdog remains active.
Exactly one `/clock` publisher is required.

Every production geometry emission in that interval with the expected
instance/generation enters both rate denominators. `TOP_ONLY`, `prior`,
support-unobservable, support-unstable, `hold_track`, stamp-mismatch and failed
rows after `t_steady` remain in the denominator; no result-dependent trimming,
extra warmup, sliding-window search or best-subwindow selection is allowed.
Rows at exactly `t_steady + 8.000 s` are excluded. Missing/non-finite row stamps
make the attempt `evidence_invalid`.

The manifest must prove `/clock` reached the end boundary and report the exact
start/end stamps, transition rows, scored rows, category counts and capture
coverage. The interval must contain at least 30 emissions. The independent
`>=4 Hz` output bar over exactly `8.000 s` requires at least 32 accepted
semantic geometry emissions; an output gap is not hidden by a smaller
denominator.

## Attempt classes and budgets

Generation 3's terminal classifier remains unchanged:

- `eligible_pass` advances the slot;
- `eligible_fail` stops the campaign after failure capture;
- a `known_detector_miss` is unscored only with the complete conjunctive proof
  already required by generation 3;
- `infrastructure_invalid` and `fixture_invalid` are unscored and bounded;
- missing or unreplayable required artifacts are `evidence_invalid` and cannot
  close PF-R7.

Each accepted slot contains six eligible cases: two carryon, two standard and
two large, using the predeclared deterministic XY/yaw seed matrix. Pass
requires three independent accepted slots. Per slot allow at most 12 attempts,
six total exclusions and three consecutive exclusions for one size. The whole
campaign allows at most 36 attempts, two full stack resets and 45 wall-clock
minutes. One `eligible_fail` stops the campaign. Budget exhaustion is
inconclusive and releases the simulator.

## Acceptance metrics

All G0-G3 deterministic, interface, synthetic, stamp/TF/state, compatibility
and fault-injection suites must pass once with zero failure, error or skip.
For every eligible case:

- `t_first_valid_top - t_proposal <= 1.4 s`;
- `t_first_FULL_3D - t_proposal <= 1.4 s`;
- `t_steady - t_proposal <= 1.4 s`;
- fixed steady interval duration is exactly `8.000 s` in ROS time;
- at least 30 scored emissions and accepted semantic output `>=4 Hz`;
- conditional valid-top rate `>=0.95`;
- conditional `FULL_3D` rate `>=0.95`;
- top Z P95/max `<=15/25 mm`;
- support Z P95/max `<=15/25 mm`;
- height P95/max `<=25/40 mm`;
- XY-centre P95 `<=30 mm`;
- width and depth P95 `<=50 mm` per axis;
- false measured-height, accepted online fake cargo, stale/cross-epoch scored
  or fused data, and online GT/spawner geometry reads are each exactly zero;
- accepted semantic geometry output `>=4 Hz`;
- every configured bounded buffer peak `<=maxlen`, pending-work Q4 mean
  `<=0.5 * maxlen`;
- executor-lag Q4 mean `<=0.20 s` and `<=1.25 * Q1 mean`;
- workload-adjusted RSS coefficient `<=2 MiB/min` for each online perception
  node, with each size represented by at least two eligible occurrences and at
  least ten RSS samples per occurrence; and
- final teardown leaves zero relevant launch, Gazebo, bridge, probe and eval
  processes.

All metrics aggregate per case first. Every case must pass; slots and the final
campaign use no cross-case averaging to mask a failing case. The three slots
are consecutive accepted slots under the bounded exclusion rules.

## Required implementation and offline tests

Before simulation, implement the support-ready boundary and fixed-duration
window in the reusable evaluator/live backend. Production perception behavior
and thresholds must remain byte-for-byte unchanged except for read-only
diagnostic exposure needed to prove support-history admission/count.

The focused classifier/reset/window suite must pass three consecutive times
with zero failure, error, skip or retry. The affected Gate4 suite and PF-R10 RSS
suite must pass once with unchanged results.

Required fixtures include:

1. The saved 160-row `carryon_00` sequence selects dump frame 19, stamp
   `29.106`, as `t_steady`, retains the preceding 19 transition rows, reports
   `140/141 = 0.993` only for the available tail, and returns
   `window_complete=false` because the dump does not contain eight seconds
   after `t_steady`. It must not pass generation 4 offline.
2. A synthetic sequence proves the half-open eight-second boundary, including
   rows exactly at start and excluding rows exactly at end.
3. `95/100` `FULL_3D` passes and `94/100` fails without changing the `0.95`
   threshold.
4. Pre-ready `hold_track` and four admitted stability-fill rows are retained as
   transition evidence but excluded. Any `hold_track`, unstable,
   unobservable or stamp-mismatch row after `t_steady` remains scored.
5. No ready boundary or no first `FULL_3D` by `1.4 s` fails. Missing stamps,
   an incomplete eight-second interval, fewer than 30 rows, or unprovable clock
   closure cannot pass.
6. Quarantined stale rows remain diagnostic, while any stale row scored or
   fused remains an immediate failure.

## Exact live procedure

After tests pass on the clean revision and the exclusive simulator slot is
free, run one generation-4 bounded campaign:

```bash
python3 scripts/pf_r7_bounded_acceptance.py \
  --out docs/status/evidence/platform_free_height/<g4-run>/ \
  --slots 3 --eligible-per-size 2 --max-attempts-per-slot 12 \
  --max-exclusions-per-slot 6 --max-consecutive-size-exclusions 3 \
  --max-stack-resets 2 --campaign-timeout-sec 2700 \
  --steady-start support-window-ready --steady-window-sec 8.0 \
  --recovery-limit-sec 1.4 --ros-domain-id 7
```

The owner must run `scripts/stop_sim.sh` and the clean-room residual check
before launch, between stack resets and on every terminal path. It must require
zero prior `/clock` publishers, exactly one after launch, and healthy camera
and inference rates. It may not start alongside POS-1 or any other Gazebo
stack.

## Evidence and dump matrix

Evidence root:
`docs/status/evidence/platform_free_height/2026-09-15_pfr7_g4/rev_<commit>/`.

| Boundary | T1 trace | Failure trigger | T2/T3 payload | Window | Format / budget | Replay or inspection |
|---|---|---|---|---|---|---|
| sensor/TF to proposal | stamps, rates, TF, bbox/class/confidence, instance/generation, queue/drop counts | no accepted proposal by 1.4 s, clock/rate fault | RGB, depth, camera info, TF, raw/eval proposals and separate GT | 1 s before spawn through 2 s after trigger | MCAP + JSON/PNG, <=50 MiB per attempt | classifier replay and manifest inspection |
| proposal to exact-stamp measure | cargo/raw stamps, source, join/gate reason, instance/generation | accepted proposal but missing/mismatched measure | proposal, mask, synchronized depth/cloud, filtered cargo cloud, join buffers | 1 s before through 2 s after divergence | MCAP + NPZ/JSON, <=60 MiB | boundary replay |
| support readiness and steady window | admitted flag, history owner/count/size, candidate/inlier/residual/side coverage, `t_proposal`, `t_steady`, start/end `/clock` | readiness >1.4 s, incomplete interval, rate/geometry failure | all transition and scored rows, support inputs/candidates, raw/cargo clouds, exact window manifest | proposal through 2 s after fixed window or trigger | JSONL + NPZ, <=100 MiB normal, <=200 MiB failed case | fixed-window replay |
| geometry to verdict | category, errors, numerator/denominator, class decision | threshold or class inconsistency | exact classifier inputs/outputs and reference | full bounded attempt | JSONL, <=10 MiB | verdict replay |
| lifecycle/resources | state transitions, PID/process/clock/GPU, buffers, RSS and lag | timeout, duplicate clock, crash, resource bar | logs, process snapshots, C2 raw/summary and reset ledger | 5 s before trigger through teardown proof | JSONL/text, <=25 MiB | reset tests and verdict inspection |

T0/T1 are mandatory for every attempt; T2 is mandatory for every exclusion or
failure. T3 is enabled only after T2 localizes an unresolved module and is not
timing-scored. Every failure manifest must say `capture_complete=true` and
`replay_possible=true`. Retain all failed/excluded cases and final passing
summaries. Limits remain 500 MiB per slot and 1.5 GiB per campaign; T1 overhead
must stay below 5% wall time and 75 MiB RSS.

## Completion

PF-R7 generation 4 passes only when the clean-revision rule, offline tests,
G0-G3, all per-case G4 metrics, G6/resource bars, three accepted slots,
evidence health and zero-residual teardown all pass. A generation-4 pass does
not rewrite generation 3: G3 remains a historical scored failure superseded by
this clarified acceptance definition. Gate 5 real-data acceptance remains
inconclusive until the independently referenced real dataset is available.
