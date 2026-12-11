# Wave A certified layout tie pruning — blocked at G2-WA

**Result: not accepted as a performance optimization.** G1-WA passes; G2-WA fails wall time and RSS. All seven scored units are PLAN_READY with valid raw-byte-bound native six-leg certificates. The flag remains OFF by default; no production promotion or Wave B work occurred.

Authority: `docs/plans/PLANNING_WAVE_A_LAYOUT_TIE_PRUNING_20261211.md` at `f8d6548868d10a46d2045521ae4a812b29e5ffe2`. Implementation/scored revision: **`f0c7681a7dcb10ac54ece4044cf1463fea82792b`**, clean before every scored unit and after the full sequence. Worktree: `/tmp/elfin-planning-demand-v2`, branch `perf/planning-demand-digests-20261210`. Track 1 client base `2480ba4c` is retained under the user's ruling; its historical G2-T1 failure is not reclassified or rescored.

## Implemented scope

- Explicit typed `prune_certified_layout_ties=False` in SearchConfiguration, prepare parameters and replay CLI. OFF preserves the previous configuration identity; ON has distinct ownership identity.
- Only a live certified incumbent in lexicographic priority mode, outside adjacent-depth selection, authorizes pruning a complete finite eight-field score `>= incumbent[:8]`. Partial-prefix `strictly_dominated_prefix` retains strict `>` semantics.
- Enqueue, stale pending cleanup, dispatch/deferred resume and active cursor boundaries emit `position_layout_tie_pruned` with scope `certified_layout_tie_not_infeasibility`. Closed cursors drop iterator references and active consumers; certified dependency roots remain pinned.
- Following the first diagnostic, WP-A.2 applies the same exact attachment-aware score immediately before bound admission. No nominal/contact producer is rejected on one target's score: compact/frontier children may still be strictly better.
- Native kernels, full 10 ms six-leg certification, raw certificate hashing, joint winding, fallback, 1200 s budget, 32/64/32 quotas, improvement window, 2 GiB session limit and production defaults remain unchanged.
- Replay evidence integrity is checked before owned native teardown. Actual raw/stored byte hashes and request/response pairing are verified; this verification runs outside measured preparation callback time and is symmetric across variants.

## Controls and readiness

Final installed suite: **371 passed, 0 failed, 0 skipped** (`controls08/installed.xml`, `origins.json`). It includes the retained 264 Track 1 controls, all additional plan-listed controls, 30 new layout-pruning controls and 6 capture-integrity controls. B1–B7 cover exact ties at same/different positions, better dimensions 3–8 and depth, failed attempts, flag OFF, adjacent selection, suspended cursor release and event/shadow accounting.

The real native fixture ran on CPU 10/11, domain 224. **15 archived fixed witnesses have 0 verdict differences** between B0, WA and the archived results (`fixed_witness01/result.json`). Native bytes are identical after both isolated builds. Readiness01 and readiness02 passed (2.83/2.84 s); all owned children exited with code 0. Readiness02 also exercises durable-byte verification before teardown.

Acceptance arithmetic was qualified through 21 healthy/negative real CLI controls (`gate_controls04/results/result.json`); that qualification is not product performance acceptance. Initial fixture assertions, missing helper import path, a gate-control configuration error and the first archive corner-decoding type error remain preserved in their numbered attempts.

## Non-scored producer-tail decision

| Diagnostic | Changes | Preparation s | Winning-layout s | Post-winning search tail s | Post-winning tie RPCs |
|---|---|---:|---:|---:|---:|
| diag_seed0_01 | WP-A.1 | 440.933 | 32.287 | 382.326 | 0 |
| diag_seed0_02 | WP-A.1 + exact pre-admission WP-A.2 | 418.524 | 33.470 | 358.371 | 0 |

The first tail exceeds 25 s, triggering WP-A.2 as prescribed. The second diagnostic still misses the intended performance envelope. No budget/quota changes were made to hide this result. These diagnostics are not scored savings.

Diagnostic01's optional duplicate collection log reached its 64 MiB cap (`T1_BYTE_LIMIT`, measured emit fraction 0.617%). Its partial log, health failure and complete raw response/RPC archive are preserved. Diagnostic02 and every scored unit symmetrically disable this optional duplicate collector; ordinary complete response traces and native raw boundaries remain enabled. **Total built-in trace overhead was not independently measured; the <=2% trace bar is `not_evaluated`, not passed.**

## Scored matrix

Same archived 2.01 m inputs03, CPU 10/11, domain 224, Atlas OFF, EIT*, V2, ordered routing, direct check OFF, reference pipeline, priority, identity/contact reuse and demand expansion. Input SHA-256: `41ef98f7430e0035ce23edb7508292504aa5a3c241f0026091ea003b24f9f248`.

Order: seed0 B0→WA; seed1 WA→B0; seed2 B0→WA; then seed1 WA_off paired against the already-recorded seed1 WA_on. No scored rerun or best-attempt selection occurred.

| Unit | Preparation s | First cert s | Winning 8-D s | Post-winning search tail s | Post-winning tie RPCs | Observed aggregate RSS MiB | Nominal trajectory s |
|---|---:|---:|---:|---:|---:|---:|---:|
| seed0_B0 | 383.542 | 12.267 | 80.857 | 297.537 | 23 | 1498.57 | 71.607 |
| seed0_WA | 417.693 | 10.082 | 26.706 | 365.847 | 0 | 4106.20 | 74.966 |
| seed1_WA | 410.250 | 10.342 | 28.097 | 356.622 | 0 | 3997.21 | 79.478 |
| seed1_B0 | 349.670 | 13.674 | 66.287 | 280.313 | 25 | 1316.90 | 77.773 |
| seed2_B0 | 350.992 | 11.377 | 61.924 | 286.158 | 21 | 1303.80 | 55.571 |
| seed2_WA | 430.852 | 11.838 | 28.889 | 375.743 | 0 | 4006.27 | 118.446 |
| seed1_WA_off | 295.362 | 11.462 | 39.962 | 252.338 | 21 | 1266.69 | 62.377 |

All seven units pass capture integrity, replayability, process health and selected raw certificate `sha256(raw_request + raw_response)`, with exactly six valid native legs. Raw/stored SHA errors: **0**. Exclusive time closure error: **0 s** for every unit. No surviving owned native process is recorded.

All three paired selected layout vectors are exactly equal:

`[False, 10, False, 0.0500000000000002, 820, 6, 0.0, -2.220446049250313e-16]`.

Every unit's measured dimensions, WORLD occupied corners, translation and quaternion are recorded in `attempt01/audit.json` (`occupied_world_corners`, `dimensions_wdh`, `selected`). Layout equality does not assert identical grasp, joint branch or trajectory.

- Post-winning exact-tie certification RPCs: **23→0, 25→0, 21→0 (100% reduction each)**. The first certification establishing the final observed layout is excluded from the waste count.
- Paired wall reductions: **-8.90%, -17.32%, -22.75%**. Median of the three paired reductions: **-17.32%**, versus required +50%; all three also fail +35% individually.
- RSS: maximum WA **4106.20 MiB**, maximum B0 **1498.57 MiB**, permitted **1530.57 MiB**. This is the maximum simultaneous sampled sum, not a sum of independent process high-water marks.
- Same-code seed1 OFF→ON: **295.362→410.250 s**, observed **38.90% slower**; post-winning ties **21→0**. This finite pair is not a fleet-rate estimate or deterministic native-IK counterfactual.

## Why the performance gate fails

The baseline stops at `BRANCHES_CAP` after 32 branches. Every WA run consumes only 5 slots / 5 native opportunities / 5 branches and continues to `NO_REMAINING_LAYER_ALLOWANCE` after producer exhaustion. Keeping the original budgets exposes a much longer upstream stream; removing native tie work does not remove contact generation, quality evaluation, compact placement and frontier enumeration for its remaining proposals.

Diagnostic02's disjoint post-winning costs include frontier **92.180 s**, compact placement **86.431 s**, contact quality **72.808 s**, scheduler enforcement **42.413 s**, and contact proposal **17.396 s**. These are interval partitions, not sums of nested gross timings. Exact pre-admission pruning occurs after most of these costs. A two-field tie shortcut would be unsafe and was not introduced.

Response trace growth is a separate measured problem. WA full responses are approximately **503 MiB raw / 75 MiB gzip**, exceeding the plan's 40 MiB response budget. Peak sampled WA RSS occurs after `search_finished` but before preparation callback completion: see `memory_phase_audit.json`. The corresponding latest session-accounted memory is about **180 MiB**. This localizes the RSS peak to response construction rather than establishing a session-cache leak. No memory limit or accounting rule was changed.

## Trajectory duration review

Seed0/seed1 nominal duration changes are +4.69% / +2.19%.

**🔴 Seed2: 55.571→118.446 s, +113.14%, exceeding the +15% review line.** Carry accounts for almost the entire difference: **36.365→99.257 s**, joint-space polyline length **8.372→23.232 rad**; the other five leg durations are nearly unchanged. This pruning policy intentionally stops same-layout duration competition. The observation demonstrates a substantially longer retained certified carry path; it does not by itself prove which IK restart or arm branch caused it. Native nondeterminism remains unchanged and deferred to Wave B. No promotion is authorized by this result.

## Evidence, limits and closure

Evidence root: `docs/status/evidence/planning_wave_a_layout_tie_pruning/20261211/`. `manifest.json` indexes the plan, revisions, controls, diagnostics, all seven raw unit manifests, audit, gate summary and isolation results. All failed attempts remain intact. Each scored unit is below 200 MiB; total campaign is below 2 GiB. The separate response-budget failures and unmeasured total trace-overhead bar are explicitly retained in `gate_summary.json`.

Source/install parity: **314/314 WA modules**, **312/312 frozen B0 modules**, unchanged throughout scoring. Native SHA-256 before/after matches B0 for all three producers. Primary `/home/adamliao/work/elfin_humble_ws/install/` fingerprint has **0 changed paths**. No Atlas overlay, Gazebo, main-install write, production-default promotion or 2.117 m substitution occurred.

Reproduce the audit (expected exit 1 because G2 fails):

```bash
source scripts/setup/env.sh
source /home/adamliao/work/elfin_humble_ws/install/setup.bash
/usr/bin/python3 scripts/production/planning_wave_a_audit.py \
  --campaign docs/status/evidence/planning_wave_a_layout_tie_pruning/20261211/attempt01 \
  --output /tmp/wave-a-independent-audit.json
```

The original `attempt01/spec.json` preserves every exact scored argv. The blocked result is delivered without changing the acceptance bars. Further producer-level bounds, trace granularity changes, native IK repairs or search-policy revisions require a separate follow-up scope; they are not silently added to this wave.
