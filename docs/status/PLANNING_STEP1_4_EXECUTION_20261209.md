# Planning STEP1–4 execution status

Implementation: f3fa404e8969838c31420be1a58070cebd18dc8f; isolated /tmp/elfin-planning-step1-4, perf/planning-step1-4-20261209. Main install and src untouched. No simulation.

## Completed STEP1 work

- Accepted P1 commits inherited from7a76c450.
- 1e481fce: observation generation begins after initial freshness; original per-box allowance/caller deadline remain binding. Final validation and fallback still required.
- f3fa404e: contiguous float64 broad phase using original arithmetic, unchanged SAT and ordered full records.
- Isolated colcon build passed;69 installed behavioral controls passed. Test discovery initially failed due cross-package fixtures/ROS launch pytest auto-loading; failed logs preserved.
-1024 bindings, alternating3rounds: exact records, median CPU5.084079→0.109413s (46.5x local).
-17636 authentic run03 queries×6rounds: all hashes verified, all results exact; median CPU86.162319→1.266400s (68.0x local). Original baseline file equals4c0af191 by SHA.
-150 candidates/150 scores/165 admissions/3 batches×6 traversals: complete ordering equivalent; median CPU {'old': 9.785976009999999, 'new': 8.936026586}. Excluded only evidence replay hash containing capture time, consistent with prior judge.

## Failed gate and consequences

Peak RSS KiB old=[131504,132172,131876], new=[133136,132676,133104]. Maximum132172→133136 (+964KiB,0.73%); median131876→133104. No exception applied: resource gate FAILED. Implementation is experimental, no promotion. STEP2–4 remain not_started_prerequisite_failed. C++ escalation threshold is not met (full new prefilter CPU<15s). Do not use extra allocation as proof of a specific memory owner: allocation profiling remains needed.

Full-replay wall times overlapped short untimed diagnostics; process CPU/ru_maxrss are reported, no clean whole-system wall claim. Fixed historical-work upper bound if prefilter cost vanished entirely is631.9/(631.9−113.738335)=1.2195x. Search may do extra work within unchanged improvement window; this is not measured return speedup. A0 live benefit, full preparation/layout and observation closure remain unmeasured.

## Evidence

`docs/status/evidence/planning_step1_4/20261209/manifest.json`, `acceptance.json`, `traversal_acceptance.json`, `full_*.json`, `installed.log`. Heavy traversal captures retained locally. All task replay processes completed.

## Generation5: redundancy removed, user-authorized resource gate passed

3a838ca6 removes retained per-obstacle half-extents and constructs packed arrays directly.69 installed controls passed. Full17636 calls, three alternating pairs: median CPU86.007670→1.263544s; maxRSS132536→132600KiB (+64KiB), within frozen+2MiB amendment. Original failed gate preserved. Request memory cap remains1GiB. No allocation-level claim that the entire RSS difference is attributable to this deletion.

STEP2 started with installed cProfile of150-candidate prefix. Ordered outputs match previous prefix exactly.13242 FrontierRanking.key calls take7.726s cumulative;5586 _components calls take6.974s cumulative, nested within key (do not add). This identifies a concrete ranking hotspot but is NOT a decomposition of the full run03 140.49s scheduler gap. Full preparation function profile, score factorization, pruning and deduplication comparison remain pending; no STEP2 performance gate claimed. Evidence g5/manifest.json.
