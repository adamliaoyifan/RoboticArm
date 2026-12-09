# ST-1B observability and isolated G0 — acceptance remains open

Owner: eng/codex/gpt-6. Frozen base: `cde4ea29849c6358d4fa19a883a5cf6a5e30500a`.
Generation 2 incorporates the user's permission for additive timing_cpu diagnostic memory growth. No limits, eviction algorithms, pinned protection, native search policies or safety thresholds were changed.

## Implemented

- Additive CPU clocks and independent preparation/scheduler stages; generator advancement is timed without eagerly consuming proposals.
- Every incremental scan has monotonic endpoints and CPU durations; detailed root samples remain bounded as before.
- Direct adopted witnesses are separate from cumulative dependencies. Ordered aperture composites exclude abandoned attempts; local phase seed indices select atlas provenance. Shared refs are deduplicated with role/leg labels. Native payload identities are weakly held.
- Explicit G0 profile; clean isolated 12-package build followed by Python-only refreshes in build-g0/install-g0/log-g0. No Gazebo launches.

## Verification and limits

Evidence directory: `docs/status/evidence/planning_step1b/20261208/`.

| Gate | Observed result |
|---|---|
| A/B behavior | Frozen input, normal/cancel/deadline/tiny-quota/priority controls, two runs per version: identical call/score/digest/pose summaries. This matrix is bounded evidence, not universal equivalence. The priority fixture's actual incumbent coverage is recorded in the JSON. |
| Timing + CPU | Real monotonic short preparation sample: untimed gap 1.437%; 30/30 timing rows have finite nonnegative CPU; interval-union closure 0. Accounting reconciliation 0, exact overlap 0.010513552 s. This is not a live latency measurement. |
| Direct dependencies | Six new behavioral tests, including failed aperture exclusion, real batched roles, shared witness deduplication and selected native seed provenance; two installed runs pass. |
| Regression | Installed focused search/session/preparation/coverage/admission and historical ST-1A regression pass; exact final count and command list recorded in manifest/logs. |
| G0 provenance | 299 Python modules (original 298 plus new provenance module), 67 published assets, zero drift; 6 native binaries match build outputs and have GNU Build IDs; source manifest retained. Historical backup assets and ROS 1 .launch files are excluded by the existing description CMake installation contract. |
| G0 parameters | All 13 specified launch settings match after evaluating installed launch resolution with the G0 profile. Collision policy is 0.001 m. The native 50000 cap is source/default provenance only; no runtime parameter query was performed. |
| Primary install | 6556-file pre-G0 inventory versus post-build/verification: zero changes. Inventory began after initial source tests, so it cannot establish a whole-task pre/post claim. |
| Overhead | **FAIL:** baseline median 0.018602132 s versus current 0.019938879 s, **+7.186%**, above 5%. 45 batch samples/version, 10 preparations/sample, 3 alternating rounds; deterministic native doubles. |

## Preserved failures and diagnosis

The first A/B fixture reconstructed ROS scene bytes independently; even baseline repeats had different plan digests. Freezing one pickled context/candidate removed that confounder. The original outputs remain preserved. Exact root cause of scene-byte nondeterminism was not investigated as a product change.

The eviction regression first demonstrated the expected eviction, then hit diagnostic-memory growth during the separate tombstone lookup. The test now releases the artificial quota after asserting eviction and before checking the tombstone; it still asserts no backend replay. Resource-limit behavior is tested separately. No production quota was increased.

Profiling the short control shows memory traversal is the main extra cost (30 preparations: accounting cumulative 0.633 s baseline versus 0.697 s initial instrumented version). Weak provenance identities prevent extra payload ownership, but do not meet the performance gate. No acceptance thresholds were relaxed.

## Replay

Use `/usr/bin/python3` after `source scripts/setup/env.sh`; set `PYTHONDONTWRITEBYTECODE=1` and source `install-g0/setup.bash` for installed checks. Copy `src/luggage_planning/test` to `/tmp/st1b-installed-tests/test` so its conftest cannot insert the source package. Include that test directory and `src/luggage_perception/test` in PYTHONPATH while preserving the ROS paths. Disable pytest plugin autoload; no native/simulator fixtures are used.

`verify_step1b.py --controls` uses `frozen_control_fixture.pkl`; `--benchmark` measures 15 batches of 10 preparations after 3 warmups. Baseline package files can be restored with `git archive cde4ea29849c6358d4fa19a883a5cf6a5e30500a src/luggage_planning/luggage_planning` into an isolated temporary directory and prepended to PYTHONPATH. Preserve installed message dependencies. Run the baseline/current benchmark in alternating order without other verification workloads.

`audit_g0.py` verifies installed origins, source pairs, ELF Build IDs, launch resolution and primary inventory. `measure_timing.py` preserves the complete bounded trace. The `verify_step1b.py --inspect-equiv/--inspect-timing/--inspect-deps/--inspect-g0` switches display saved records.

## Outstanding acceptance

Do not close ST-1B as passing. Reduce diagnostic traversal cost within the existing ownership policy and rerun overhead; strengthen matrix coverage for multi-incumbent replacement and actual eviction, and complete native-cap resolution evidence. Whole-task primary-install identity cannot be retroactively established from the later inventory. No full-chain/live reliability or performance claim is made.

## Continuation closure — 2026-12-09 (supersedes outstanding technical results above)

Evidence: `docs/status/evidence/planning_step1b/20261208/closure01/manifest.json`.
The historical failed results above remain unchanged. This continuation preserves limits,
root ownership, reference accounting, pinned protection and eviction rules. Exact built-in
container/scalar fast paths avoid redundant dataclass checks; cached immutable boundaries
avoid allocating an unused cycle probe. Dataclass subclasses keep the original precedence.

| Item | Final observed result |
|---|---|
| Controlled overhead | 45 samples/version, ten preparations/sample: baseline median 18.561753 ms, instrumented 19.342159 ms, **+4.2044%**, passes ≤5%. Original +7.186% and first continuation +7.802% failures retained. This is diagnostic-control overhead, not live speedup. |
| Extended A/B | Two consecutive runs/version identical: three actual incumbents/two replacements; actual eviction of one unprotected result; pinned incumbent retained and evicted-attempt tombstone prevents replay. |
| Diagnostic memory | Eviction control before insertion: baseline 133155 bytes versus current 139431; final 138698 versus 150478. Permitted additive growth, no production cap change. |
| Accounting semantics | Five same-object mutation/release steps: exact charged bytes, nodes, roots and reference counts equal to frozen baseline, including sharing, cycles and dataclass dictionary subclass. |
| Installed tests | **194 passed**; eight direct-dependency/closure controls pass in that suite and again separately. Includes historical ST-1A eight tests. |
| Timing | 30/30 finite nonnegative CPU rows; untimed 1.3610%; interval closure 0; accounting overlap min=max=0.009801449 s. |
| Isolated G0 | 299 Python modules, 67 published assets, zero drift; six native build identities and all thirteen launch settings match. |
| Native cap | Installed node parameter service reports **50000**, EIT*, direct check false, seed 1, joint step 0.01. Fixture robot only, zero solver calls/Gazebo launches; node exits normally. First probe's executor-context harness failure is preserved. |
| Primary installation | Continuation pre/post inventory: 6556 files, zero changes. This does not reconstruct the missing original task-start inventory. |

All presently executable technical checks above pass. Overall frozen acceptance remains
**blocked on historical Gate 7 scope**, pending an explicit review disposition of the
missing original pre-source-test inventory. Do not silently waive it or claim whole-task
installation immutability. No simulation, full-chain performance, reliability, or capacity
claim is made. The bounded controls establish only the listed cases.
