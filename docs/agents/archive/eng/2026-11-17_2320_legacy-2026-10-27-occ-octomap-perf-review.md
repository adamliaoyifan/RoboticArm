# 2026-10-27 -- Q-20261026-9 performance evidence review

- migrated_at: 2026-11-17T23:20:07+08:00
- historical_import: agent-contract-20261117
- historical_note_time: unknown
- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Reviewed archived reports, per-window summary, measurement harness and instrumentation source at 91cd5f08 against plan 545090eb. No product edits or performance reruns. O5 remains FAIL; OCTOMAP-OBSERVATION remains open and backend comparison remains blocked. Existing evidence strongly prioritizes active-key std::set accumulation over exterior DDA, but the measured 78.4% span includes index conversion, active-domain checks, free/hit insertion and counters; it is not an isolated insertion measurement.

## Verification

- Read BOTTLENECK_REPORT, PROFILE_OVERHEAD, MANIFEST.json, REPLAY and campaign/aggregate_reports harness sources.
- Recomputed six stages/off window ratios from report/summary.json (0/20 boxes, 30k, three repetitions, n=30 per arm): P95 ratios 0.9934, 1.0035, 0.9939, 1.0123, 0.9875, 1.0185; max ratios 0.9688, 1.0074, 0.9940, 1.0227, 0.9927, 0.9893. All meet 1.10/1.20. Published pooled n=90 ratios are descriptive; these per-window results support the limited 30k qualification.
- observer.cpp RayFilterDedup includes per-key index_from_key, domain_->active and frees.insert; hits.insert runs at most once per endpoint. Counted duplicate insertion attempts are not unique free cells. types.hpp constructs temporary arrays in operator< source; actual temporary runtime cost and comparison counts are not separately measured and may be optimized by the compiler.
- AB/BA harness uses persistent separate workers, alternates invocation per frame, resets per repetition and shares frozen input paths/hashes. This is source inspection, not a fresh replay or exhaustive hash audit.

## Review findings

1. A's ~4.1M active visits and ~75% duplicates, C's ~60M inactive visits at 264–277ms, and repeated-endpoint controls together strongly implicate active-key set lookup/insertion. C's integer-bounds early rejection does not isolate the cost of A's full active-domain predicate. Do not attribute exactly 78% to insert or claim measured ~20 comparisons per insert; log2(1M) is only a complexity scale.
2. True surface cache and post-update rebuild are distinct. Fast cache hits do not waive the rebuild performance failure.
3. The full frozen measurement matrix is incomplete. MANIFEST records 10805.6s (~3h), while the plan allows 8h; campaign.py hard-codes 30k-only overhead/diagnostics and unconditionally marks oh_100k/diag_100k not_evaluated. No evidence here establishes budget exhaustion. Preserve these as unmeasured and describe execution as a reduced matrix, not full-plan completion. Dedicated cold/saturated surface windows are also 30k-only.
4. C offset0 is an unmatched fixture/oracle case, not a product correctness verdict; excluded comparisons must stay explicit. Optional b33 was not measured, so this campaign provides no new matched comparison against the original grid backend.
5. Prioritize a semantics-preserving accumulation implementation experiment with identical per-frame hit/free sets and probability updates. Do not skip rays merely because cells/map were previously saturated: later observations can change their state.

## Follow-up: optimization options, not implementation authorization

User asks how to address attribution, logarithmic set lookup and comparator temporaries, and which costs are necessary. Recommend a frozen-input isolated diagnostic of current key accumulation, using batched replay/sampling rather than a timer around every key. An instrumented comparator may count comparisons in a separate diagnostic build, never its timing as production performance. Compiler output or a focused AB comparison establishes whether explicit lexicographic comparison changes executable cost; no assumption that array temporaries allocate or survive optimization.

Primary candidate: a bounded frame-local cell accumulator owned by ObservationStore, using checked linear cell IDs and FREE/HIT flags plus a touched-ID list. Repeat visits do constant-time flag checks; HIT dominates FREE; apply each touched cell once per frame. Reset only touched flags (including error paths), and never persist frame dedup semantics across observations. If existing deterministic ordering is part of the contract, sort unique IDs in original x/y/z order before applying updates; compare probability trees and snapshots, not merely key counts. A hash set with reserve is an alternative when dense bounds are too large; it has expected rather than guaranteed constant-time operations and requires memory/ordering evaluation.

UldDomain may own an immutable active-cell mask computed from its existing center/hull predicate at configuration creation, invalidated by a new geometry/resolution identity. This removes repeated floating geometry tests without changing endpoint continuous-domain admission. Bound dense allocation/overflow explicitly. For the archived 4,344,244-cell grid, a uint8 flag array is ~4.34 MB and a full uint32 touched list up to ~17.38 MB, excluding capacity and all other map storage; an active uint8 mask adds ~4.34 MB. Values are illustrative, not measured peak memory.

Necessary semantics: optical-Z/finite/TF validation; exact active-domain admission; free/hit evidence from valid rays; within-frame dedup and hit precedence; probability updates for each unique affected cell; consistent map/snapshot publication. Neither balanced-tree lookup per duplicate nor recomputation of immutable geometry is required. Full-ray exterior traversal is not the first optimization target at measured 1.4% DDA. Existing surface rebuild remains a separate bottleneck. Prior-frame saturation never authorizes dropping current evidence. No code changed or new performance gate claimed.

## Follow-up: user-proposed OccupancyGrid / KeySet design review

Checked installed OctoMap headers and observer/configuration/restore code at 91cd5f08. KeySet is unordered_set with KeyHash; official computeDiscreteUpdate snaps selected endpoints to key centers. User's keep-first-original-endpoint scheme is a deliberate custom approximation, not that algorithm. Hash accumulation with discretize=false is the recommended first implementation unit; discretize=true requires separate semantic tests and remains default-off.

Required refinements before implementation:

- Distinct endpoints in the same key can traverse different free keys. At chamfer/wall boundaries they can also differ in continuous endpoint contains(), even when key and cell-center activity match. Compute occupied admission over all original endpoints if preserving hit evidence; use representative endpoints only for the explicitly approximate free-ray option. Test reversed ordering and a same-key inside/outside pair; repeated identical points alone cannot demonstrate these properties.
- Avoid accepting independent ULD and OctoMap endpoint vectors as equally authoritative. Accept one ULD observation/origin, derive translated coordinates inside the grid via the immutable domain, or enforce length/identity contracts if paired arrays are retained.
- Grid owns OcTree and probability profile, Store owns synchronization and publication. Configuration must flow through every package entry point; loader support without constructor wiring is insufficient. Existing digest hashes raw YAML bytes: adding even a comment changes it. Preserve default config bytes for exact old digest compatibility; true must produce a distinguishable identity.
- Preserve restore failure atomicity: deserialize/expand into a candidate grid, validate all leaves and rebuild candidate blocks, then swap grid and blocks together. Calling restoreTree on the live grid before domain/block validation would regress current behavior.
- Fusion timing must enclose grid.apply AND Store block maintenance. Keep nested TreeUpdate/BlockMaintenance and allocation/collection work accounted for; the proposed vector of mutations adds allocation, memory and copying to measure. Return newly known cells as mutations even if their value coincidentally equals a default old value.
- KeySet iteration is unordered. Validate exact free/hit sets, leaf probabilities, snapshots, checkpoint/restore and continued updates against the baseline. If serialization/ordering differs, investigate rather than silently weakening equality requirements. No expected speedup or O5 pass is asserted.

Review only: no package implementation or scored runs initiated.

## Follow-up: uncommitted OccupancyGrid implementation review

Inspected the user-reported uncommitted package changes in `/tmp/elfin-occ-octomap-perf-cursor-g1` on 91cd5f08. Source confirms KeySet accumulation, default-off endpoint discretization, occupied admission from all original endpoints, ULD-only collect input, Fusion enclosing apply/mutation allocation/block maintenance, and candidate-grid restore validation before publication. Configuration default YAML is not in the Git diff; loader and executable entry points pass the flag. Focused test source covers exact key sets, distinct same-key rays/order sensitivity, chamfer hit preservation and failed restore.

Two concrete follow-ups before freezing: (1) occupancy_grid.cpp increments scan.active_visits/inactive_visits/free_insert_duplicates even when profiling is Off (both collect paths), unlike the prior diagnostic-counter contract; gate optional per-key diagnostics or explicitly revise/measure this contract. (2) test_occupancy_keyset.cpp:183-203 depends on absolute primary-workspace evidence and this particular worktree and writes fixed shared /tmp filenames; use package fixtures and a unique temporary directory so fresh checkouts/concurrent tests work.

Reported P50 values imply ~13.2x dedup speedup and ~3.48x integrate speedup, but were not independently replayed in this review. No matching KeySet artifacts were found by filename in the existing run01 evidence directory; this is not a claim that artifacts do not exist elsewhere. The reported SHA, ten-frame comparison and O1 results remain user-reported pending exact artifact pointers. 695 ms integrate P50 is already above the 500 ms 30k O5 P95 threshold if measured under the same qualifying workload, but this diagnostic is not a new scored O5 verdict. Existing O5 FAIL remains; no comparison gate unlocked. Mutation logical bytes are not allocated capacity or peak RSS. No product edits, tests, simulator runs or scored campaign were performed in this review.

## Closeout plan requested by user

Scope: finish the uncommitted OccupancyGrid change based on 91cd5f082d824f3c6c43eece1a23a3223523ba22, only within src/uld_occ_observer for product changes. This is a proposed sequence, not a runnable dispatch or a new O5 pass. Keep discretize false by default, raw default YAML bytes, full ray endpoints, domain predicates and probability profile unchanged. No Gazebo, production migration or surface algorithm change in this unit.

1. Preserve the starting diff and all three untracked files plus their SHA256 manifest under a new keyset closeout evidence directory. Record original benchmark commands, fixture hashes, build flags, binary/library hashes, warmup/sample counts and raw samples; if absent, label the quoted results reported-only. Do not overwrite run01.
2. In occupancy_grid.hpp/cpp distinguish functional output (free/occupied sets and endpoint counts) from optional per-key diagnostic counters. Populate visits/generated/duplicate diagnostics only with enabled profile; Off exposes zeros/unavailable rather than fabricated observations. Keep stage timing boundaries and profiling semantics. Factor duplicated ray accumulation into one private helper if this can be done without shifting spans or endpoint admission; do not widen the refactor. Keep all probability mutations in OccupancyGrid, blocks/identity under Store ownership.
3. Replace absolute test paths with package-owned synthetic geometry/config fixtures supplied by CMake arguments or a source-dir definition. Use a unique temporary directory with scoped cleanup for generated YAML; no fixed shared filenames. Document keep-first order-dependent free evidence, all-endpoint occupied evidence, default false, and config identity in the nearest package documentation. Keep default YAML byte-identical.
4. Build Release using pinned OctoMap 1.9.8, run all registered CTest tests and package CLI tests. Behavioural tests: exact full free/hit sets versus old set accumulation; probability equality for 10 sequential frames including hit/miss conflicts and saturation; Off/Stages/Detailed equal outputs with optional diagnostics absent in Off; same-point x30 and already-unique endpoints; same-key differing rays and reversed order; chamfer inside/outside same-key occupied retention; restore+continued update equality and failed restore preserving tree, snapshot content, identity and known count. Zero mismatches required. Run the focused test once from a fresh differently named checkout and two concurrent instances with distinct temporary roots; all must pass without the old worktree/evidence paths. Run a ROS build to verify node wiring; no Gazebo. Config true/false entry-point behaviour must be demonstrated, not just loader parsing. Preserve failing inputs before retry; fix then rerun affected tests.
5. Freeze the product only after correctness passes. Commit package changes, record exact SHA, clean package status, default YAML hash, fixture/harness hashes, compiler flags and ldd/library versions. Rebuild from that commit and run CTest once; archive XML/logs. Test data can be external evidence but no tracked test may require another checkout's evidence. No scored measurements on dirty code; changes after freeze invalidate affected measurements.
6. Optional non-scored performance handoff: baseline 91cd5f08 versus new frozen SHA, Release, Off and discretize=false, same lossless O5 fixtures and same machine, under /tmp/elfin-occ-backend-perf.lock. Four groups: 0/20 boxes x 30k/100k at 1cm, original offset=.5/cross=0 seeds. Separate persistent stores, alternating AB/BA frames, 3 warmup+30 samples per window, 3 fresh paired repetitions per group. Score each window separately; pooled 90 only descriptive. Record P50/P95/max, workload and semantic checks, peak RSS plus mutation size/capacity/bytes from a separately identified diagnostic build (never per-cell clocks in Off). Measure stages vs Off on matched windows if using stage attribution; P95 ratio <=1.10 and max ratio <=1.20. Report cold/post-update/cache-hit surface series separately, 30 each per group, cache/scanned-cell proof. Timeouts/missing windows are explicit not_evaluated, not pass. Preparation/rehearsal bounded 30min, measurements 8h excluding lock wait, finish current bounded window then stop. Do not describe an early scope stop as exhausted budget.
7. Diagnostic thresholds retain original O5: integrate 30k P95<=500ms/max<=1000ms; 100k P95<=2000ms/max<=5000ms; acquire/ROI/surface P95<=100ms/max<=250ms. Nearest-rank P95 on 30 samples is sorted index28. Every required window must meet its thresholds, minimum 30 samples each. This is a finite-sample regression rule, not a guarantee of 95% long-run reliability or an SLA confidence claim. No speedup minimum is invented. A diagnostic pass does not close product acceptance: formal O5 plus previously untested O6/O7 and outstanding original acceptance items remain necessary under the original plan. If latency fails, finish bounded evidence capture and open a separate measured follow-up for Fusion or Surface; do not enable discretize or relax gates to force a pass.

Deliverables: frozen product commit, CLOSEOUT_REPORT with each test/claim and exact evidence pointer, raw timing files and replay commands, and explicitly separate implementation regression outcome / diagnostic performance outcome / overall product status. Before dispatching Cursor, bind the actual product and plan SHAs, harness command lines, input manifest and ownership in the existing lineage's next runnable generation; current uncommitted code is not dispatch-ready.

## Review of user's closeout execution proposal

Code closeout scope and three separate outcomes are sound. Performance dispatch needs corrections before execution. Inspected /tmp/observer-perf-harness/campaign.py and aggregate_reports.py; no campaign started.

- Correct P95 wording: ceil(.95*30)=29th ordered observation, zero-based index28; "28th" is incorrect. Add reporter boundary fixtures (only final two values over threshold, and exactly-at-limit values).
- Existing campaign hardcodes EV to old run01 and OLD_SHA to 9f1547f3. pair_window reuses .done solely by file existence and unlinks partial outputs. Freeze a new harness copy with explicit output/base/new/config/manifest identities; reject existing output or resume only on exact identity match, preserving partial attempts. Never run the existing main unchanged.
- pair_window checks worker ok but does not compare probability outputs. Add explicit outside-timing per-frame probability digest checks (or deterministic replay with recorded frame correspondence), preserve first mismatching input and both trees. Scope claim to measured checkpoints if not all frames are checked.
- Existing aggregate_reports.o5_verdict can pass with missing surface samples; it omits surface max and acquire/ROI checks. New reporter must enumerate every arm/group/rep/metric, require n>=30, check both P95/max, and output not_evaluated for missing required coverage. Verdict applies to candidate arm; old baseline failures are expected context. Test 29 samples, absent metric, surface-max-only failure, threshold equality, and one failed window hidden by pooled stats.
- Worker readiness and command reads block on readline without timeout; deadline is checked between windows only. Add bounded startup/frame/shutdown timeouts before measurements, preserve stderr/partial output, mark timeout FAIL and incomplete coverage not_evaluated. Waiting for a window cannot permit an infinite overrun of the 8h budget. Exact timeout policy and final driver command must be frozen with the harness revision before dispatch.
- Keep config true/false node coverage behavioural: ROS build proves linkage, not flag propagation. A tiny synthetic no-Gazebo observation/service test or the same node construction path exercised directly must show different ray counts and preserved hit admission. Restored epoch is intentionally different: compare semantic map/continuation, not identity byte equality after successful restore. Failed restore must preserve the existing full identity.

No product code edited. Implementation work may proceed with the accepted closeout scope; performance harness rehearsal and frozen dispatch must incorporate these corrections before any measured campaign.

## Frozen closeout result review

Verified worktree HEAD c5e9d5b968f84490a49877581a1e682c867aa26f and clean status, default YAML SHA d195b615a2185eae4130dc20eec86a9f25425b9040b68a3cb768aa41a105fc1d, archived frozen CTest 3/3 log, CLOSEOUT_REPORT and harness. Independently parsed all 12 paired YAML multi-document windows: each candidate has 30 scored samples; all corresponding frame tree digests are present and equal. Recomputed candidate integrate P95/max matches the report (30k P95 1192.1–1259.4 ms; 100k 2257.8–2346.6 ms). No simulations or benchmarks rerun. Correctness pass is scoped to archived regression coverage; diagnostic FAIL and product not-pass are supported.

Closeout still has explicitly unmeasured cold surface, cache_hit/scanned_cells attribution, mutation capacity/allocated bytes, and broad peak RSS coverage. Second-call latency is observed, cache mechanism is not directly profiled in Off. Current Off data cannot establish Fusion as the new dominant stage; measure the frozen candidate with qualified stage overhead before prioritizing that optimization. Surface rebuild exceeding 100ms is independently observed.

Harness follow-ups for future reuse: campaign correctness is hardcoded pass even on a semantic mismatch path; derive it from actual checks. Mismatch metadata labels first/second digest as baseline/candidate even on BA frames; label by worker identity. Neither issue invalidates these windows because independently checked digests all match, but both should be corrected before another campaign.

Evidence: docs/status/evidence/occ_owner_b1/occ_keyset_closeout_20261027/CLOSEOUT_REPORT.md and perf/windows. Three outcomes remain separate. Missing closeout measurements must not be described as a completed full performance matrix.

## Follow-up diagnostics plan

User requested detailed corrective work and missing measurements. Added `docs/plans/OCC_KEYSET_FOLLOWUP_DIAGNOSTICS_20261027.md`: harness result/digest/identity/timeout behavioural fixes; frozen c5e9d5b Off/Stages/Detailed four-group comparisons; cold/post-update/cache Surface matrix; separate frozen-product RSS and mutation-capacity diagnostic builds; finite-sample gates, failure artifacts, bounded budget and explicit not_evaluated coverage. Source inspection shows ru_maxrss is sampled after checkpoint serialization, so existing process peak cannot be attributed to mutation; new product RSS runs exclude checkpoint allocation and use separate semantic replay. Proposed plan only, no execution or dispatch. Freeze final harness/plan SHAs and replay commands before assigning measured work.

## Pointers

- docs/agents/discuss/2026-10-26_2231_occ-octomap-perf-measure-g1.md
- docs/status/evidence/occ_owner_b1/occ_octomap_perf_diag_g1_20261026/run01/BOTTLENECK_REPORT.md
- docs/status/evidence/occ_owner_b1/occ_octomap_perf_diag_g1_20261026/run01/report/summary.json
- /tmp/elfin-occ-octomap-perf-g1/docs/plans/OCC_OCTOMAP_PERF_DIAG_G1_20261026.md

## Historical provenance

Imported from `docs/agents/eng/2026-10-27_occ-octomap-perf-review.md`; original SHA-256 `be2261ad761160b8a8bbc6d5d29061c29880c3e707697845bb82400e257c2712`.
Migration time is not the original work time. Registry: `docs/status/evidence/agent_contract_repair/20261117/imports.json`.

- `historical_note_time`: unknown. Original filename has no HHMM; no explicit note-creation timestamp in original header or linked events. Lifecycle and Git commit times are not note-creation time. New filename records migration time only.
