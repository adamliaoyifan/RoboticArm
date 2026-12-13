# FA acceptance progress — 2026-12-10

Full FA-1 through FA-4 objective remains active. Worktree `/tmp/elfin-planning-step1-4`, tested revision59cb987c, main install/master/legacy default unchanged.

## FA-1 development seed0: not passed

Two complete native replays finished and native processes stopped. Input, configuration and native binary identities match frozen clean_legacy03. Event accounting11.751124s exceeds8.626s; final index share20.97936% exceeds strict20%; sampled process-group RSS1472.980MiB passes2819.86MiB limit. Event callback wall617.820s. Shadow1195 checks matched retained payload and both runs returned complete native certification.

Selected eight-dimensional layout vector and world centre equal baseline. Quaternion differs: baseline horizontal h1, event/shadow horizontal h0 (a half-turn alternative). The strict evaluator therefore does not attest exact pose equality. Do not call this proven layout degradation, or silently erase the orientation change; physical cuboid equivalence and full-plan effects require separate comparison.

Fresh expanded regression3223 passed,366 skipped,157 subtests passed, original20 failures unchanged. Fresh focused installed controls passed all three memory modes. FA-1 does not pass despite these behavioral results. No threshold/default changed; no FA-2 scored work started.

Decision: continue metadata/index cost diagnosis under the existing thresholds. Running fixed retained-trace proxy cProfile with dictionary and shard registry variants; diagnostic only, not historical full object-graph reconstruction or acceptance replacement. Preserve both profiles and all failed native results. Full prepare profiling tool for FA-2.1 prepared but not launched pending FA-1.

Evidence: `docs/status/evidence/planning_step1_4/20261209/fa_acceptance/` (`approved_plan.txt`, `freeze.json`, `fa1_gate_result.json`, `regression_comparison.json`, `installed_controls.json`, per-run manifests/raw responses).

## Refresh hot path follow-up

Measured proxy performs2,362,754 mutable polls. Removed redundant contains+getitem lookup and copying the existing mutable edge-count table, added unchanged-empty fast path and direct shard values/items iteration. Same proxy input hash/check count: diagnostic profiled CPU11.635 ->8.547s, shard selections5,313,404 ->2,950,650. Not a clean native speedup claim. Three modes each pass51 installed controls;2000 mixed mutations reconcile and release. Capacity audit on this proxy found0 recoverable dictionary-shell bytes; do not add speculative periodic rehashing based on this evidence. Full native gates remain failed at tested59cb987c; new hot-path implementation not yet natively accepted.

## Lazy position bookkeeping

Native selected-plan probe found225 knots but only28 identical positive-zero vectors; sharing these saves only26,480 index bytes, so no trajectory-contract change was made. Instead audited all cursor/restart write sites (three production sites) and deferred empty per-position storage: shared immutable empty cursor tuple and restart frozenset, tracked list allocated on first cursor, explicit immutable replacement on restart. Caller-supplied cursor lists keep their aliases. Scheduling, binding indices and visited/restarted semantics remain unchanged.

2500-position controlled fixture: payload1,690,730->950,946 bytes, index5,457,340->3,897,484 bytes, objects17,506->12,507; both representations reconcile with full scanner. This is allocation evidence, not native acceptance. Focused source53 tests pass; fresh installed controls in each memory mode and2000 mutation stress archived under fa_acceptance/logs. Next required work is revised native FA-1 event/shadow and broad regression, under unchanged gates/default.

## Native lazy-storage verification and attribution

Revision7754d619 full event/shadow replays completed, all owned native processes stopped. FA-1 remains not passed: accounting10.996080s exceeds8.626s; index share20.870698% exceeds strict20%. RSS1273.754MiB passes;1103 shadow checks agree; full certificates and exact selected pose/layout match baseline. Expanded regression3224 passed with original20 failures unchanged;65 focused installed controls pass per memory mode. No default or threshold changed.

Native first-owner attribution (`fa_acceptance/native_owner_comparison.json`) identifies retained positions as largest node-index owner:10,925,120 bytes/61,727 objects, versus12,498,896/66,865 in previous trial. Registry physical shell remains9,438,980 bytes. Different timed-search workloads prevent treating this as fixed-work isolated speedup. All production PositionOptions constructors use lazy cursor defaults; explicit eager-empty overrides are not the explanation.

Running diagnostic `fa1_native_accounting_profile` profiles only request memory boundaries using thread CPU. Frozen artifact remains7754d619; no code/install edits during run. Await actual profile before choosing another optimization. FA-2 full preparation gates and FA-3/4 remain pending, not waived.

## Native accounting profile and delta refresh

Diagnostic full prepare on7754d619 completed in621.240s, certified, capture complete, all three native processes stopped. Thread-CPU profiler around memory boundaries identifies3,659,125 `_build` calls,8,747,351 registry reads and15,462,182 shard selections;593,149 `_refresh` calls include42.405s cumulative profiled CPU (instrumented, not acceptance timing). Refresh rebuilt all field identities even after obtaining their identity multiset.

Changed refresh to reuse that multiset and build only positively changed child references once per identity; unchanged references stay retained. Acquire-before-release, child multiplicity, cycles, external mutable polling and metadata fees unchanged. Added a shared-descendant transfer control with unchanged128-element field, duplicate edges and full release. Source21 memory controls and installed16 event-memory controls pass. Three-mode broader focused controls and proxy profiling in progress. This change addresses measured CPU churn; index-share gate remains open, and no new native performance claim is made.

FA-2 diagnostic wrapper now requires explicit memory mode and records it, preventing accidental legacy/event mismatch; not launched. Initial isolated rebuild attempted discovery of whole workspace and failed because isolated dependency prefixes do not exist; retained failure log, corrected package discovery to `--base-paths src/luggage_planning`, rebuilt successfully against established underlay. Main install untouched.

Delta-refresh verification: installed79 controls passed in each of legacy/shadow/event. Initial broadened command lacked the existing scripts/production fixture path (78pass/1 import failure); failure retained and corrected environment run passed, no product code workaround. Same1244-boundary/8444-row proxy input SHA: profiled CPU8.5466->8.3035s, builds146632->142903; modest proxy result is not a native FA-1 gate. Complete native candidates differ from this limited proxy, so no full-run extrapolation.

## Full-native registry comparison and capacity maintenance

Both11d85836 variants completed with certificates and stopped owned nodes. Plain dict: accounting7.918738s, final index21.085516%; shards:10.018019s,20.619421%. Original frozen input/budget/native binaries unchanged, separate CPU pairs/domains, legacy default unchanged. Timed-search workload differs; this is diagnostic evidence, not multi-seed promotion. Plain dictionary has92,971 live entries,10,485,856-byte table; rebuilding exactly its live entries requires5,242,968 bytes. All16 shard tables likewise halve589,920->295,000 bytes. This native evidence supersedes the proxy's zero-recoverable-capacity observation for this workload, not for all workloads.

Replaced Python-dispatched shard registry with builtin dictionary operations. At memory boundaries, compact only after at least max(4096, live entry count) nodes have been retired since prior maintenance; no per-boundary scan, amortized against actual removals. Live insertion order, exact node objects, counts and search results remain unchanged. Counter shell is included in index cost. Rebuild temporaries are short-lived and still subject to measured process RSS gate. No lowered accounting fees or result eviction masquerading as compression.

New controls verify dictionary-value identity/order through compaction and retained shared descendant/pin graph after large retirement. Source24 memory/index controls pass; installed82 controls per legacy/shadow/event pass. Full native event/shadow and expanded regression still required for this revision. FA1 gates remain open.

## FA1 seed0 passed and FA2 full profile completed

285135ae FA1 development all gates pass: accounting7.928178s(-81.62%), final index17.7130%, RSS1453.035MiB,888 shadow comparisons equal; exact pose/layout/certificates equal;82 installed controls per mode;3227 expanded passes with20 original failures unchanged. Three-seed promotion remains pending, legacy default unchanged. Callback618.072 vs619.638 baseline is only1.0025x; no whole-request80% claim. Read-only decomposition:112.506s native-stage union +7.375s accounting outside native +498.192s client/wait residual =618.072s exactly; RPC wrapper/transport and uninstrumented waits are explicitly not pure solver/client CPU. Four decomposition controls pass.

FA2 full-callback thread-CPU profile completed certified, all owned nodes stopped, on285135ae/event. Instrumented wall631.033s, exclusive thread CPU536.979s. Measured11,648,541 ranking_id calls and11,978,162 pickle.loads calls (92.810s exclusive loads); repeated min/remove layout ordering costs133.327s cumulative and repeatedly decodes retained immutable bindings. PriorityRanking.evaluate5,863 calls/21.016s cumulative; MeasuredBoundaries5,833/10.442s cumulative nested within it. search_keys.py43.052s exclusive; no nested cumulative totals added.

Preserved285135ae baseline in detached /tmp/elfin-fa2-baseline, byte-identical420-file isolated install inventory fa2_baseline_install.json. Changed only non-adjacent lexicographic layout_order to one stable sorted call using the exact existing(score, candidate ID, enqueue order) key. Adjacent-region selector unchanged. Controlled200-position equivalence verifies identical order and one ID decode per position;33 relevant source and33 installed controls pass. Initial two source-test import errors were missing standard cross-package fixture path, fixed environment only. Full FA2 scoring reuse, strict pruning, deduplicated-only comparison and3seed matrix remain outstanding.

## FA2 factored scoring and exact-prefix dominance

Nominal footprint/unusable area/base topology now cached by exact pose and allowed-orientation tuple within one frozen ranking instance. Measured faces are cached by exact support bottom; no rounded-height substitution and no per-position free raster retained. Binding-dependent hull/envelope/required-clearance/corner calculations remain independent. Full score cache also includes allowed subset.

Added optional optimistic-prefix callback before bound-target screening. Only priority/nonadjacent planner installs a current-live-incumbent callback. Prefix uses the same world-to-container reconstruction and arithmetic as final scoring; strict `(upper, depth_cell)` inferiority proves no suffix/motion can win. Equality, better prefix, absent/invalid incumbent and nonfinite evidence do not prune. Trace marks strict_layout_dominance_not_infeasibility; no native quota consumed, improvement window and certification unchanged.

45 relevant source and45 installed controls pass. Frozen285135ae scoring reference vs new:1080 cases across3 maps/3 orientation subsets/30 poses/4 bindings, complete scores and face diagnostics byte-equivalent. Two deterministic runs share SHA2c80cf2f1d17bbf586c9f618cb800ae173c6797ae9d4b86e596ec409ab7369d7. Full preparation A/B, RSS, deduplicated-only and3seed gates remain pending.
