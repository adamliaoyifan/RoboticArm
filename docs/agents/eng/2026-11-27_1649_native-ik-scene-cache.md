# 2026-11-27 -- Native IK full-scene reuse

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: CAPACITY-GEOMETRY-20261127
- subtask: O1-O6
- base_revision: 4d6571200c663938f47903bb27e7f960d8e4f101
- started_at: 2026-11-27T16:37:00+08:00
- completed_at: 2026-11-27T18:49:41.538615+08:00

## Summary

Delegated O4: one native scene per immutable model, exact full-CDR identity,
query mutex and independent RobotState/ACM. Functional, five-pair performance,
full archived seed-state collision parity, resource and final identity gates pass.

## Requirement

Implement approved O4 without incremental updates or cached IK verdicts.
Preserve collision/FK/limits; verify lifecycle, full identity, isolation,
fixed-state collision parity and actual native resource use. Compare all 14,459
response-backed G7 requests over five alternating old/new pairs: median total
preparation reduction >= 20%, median request P95 ratio <= 1, RSS <= 512 MiB,
at most one retained native scene. Supplement all archived seed states once with
independently constructed fresh-scene collision comparisons; zero mismatches.

## Changed

- `src/luggage_planning/include/luggage_planning/snapshot_scene_cache.hpp`
- `src/luggage_planning/include/luggage_planning/snapshot_tool_ik.hpp`
- `src/luggage_planning/test/test_snapshot_scene_cache.cpp`
- `src/luggage_planning/test/snapshot_tool_ik_replay.cpp`
- `src/luggage_planning/test/snapshot_scene_cache_corpus.cpp`
- `src/luggage_planning/CMakeLists.txt`
- `src/luggage_planning/README.md`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/scene_cache/`: procedures, raw evidence, manifests, final identity check and report.

## Verification

- Independent `/tmp/elfin-scene-cache-20261127-build`, CMake Release, frozen G7 dependency overlay; no installed/frozen product writes. Corpus supplement built separately in `/tmp/elfin-scene-cache-corpus-20261127-build-current`.
- `ctest --test-dir /tmp/elfin-scene-cache-20261127-build -R '^snapshot_scene_cache$' -V`: pass; 530/530 fresh/cached collision comparisons, world/ACM/state/attachment/TF/padding invalidation and 100-scene replacement.
- `/tmp/elfin-compact-capacity-20261126/scripts/production/run.sh /tmp/elfin-scene-cache-20261127-build/snapshot_tool_ik_replay --controls --ros-args --params-file /home/adamliao/work/elfin_humble_ws/docs/status/evidence/capacity_geometry_efficiency/20261127/scene_cache/model_parameters.yaml`: pass; 10 controls including real S20/KDL cold/warm positives, warm limits/model/scene negatives, cold/warm collision negatives and 8 concurrent independent native API requests.
- `python3 docs/status/evidence/capacity_geometry_efficiency/20261127/scene_cache/run_benchmark.py`: pass; five alternating old/new pairs, 144,590 responses, no timed retry. Median preparation reduction 0.9704464432671794; median P95 ratio 0.738973912165779; new maximum sampled RSS 186,449,920 B; maximum retained scenes 1.
- `python3 docs/status/evidence/capacity_geometry_efficiency/20261127/scene_cache/analyze_benchmark.py`: pass; full request identity joins; all 72,295 paired success/reason outcomes agree. Each pair has 2,002 differing successful joint arrays, reported separately.
- `python3 docs/status/evidence/capacity_geometry_efficiency/20261127/scene_cache/run_corpus_collision_parity.py`: pass; 14,459 rows, zero mismatches; 2,450 colliding / 12,009 clear; full-process peak RSS 196,124,672 B; 296.194 s.
- `python3 docs/status/evidence/capacity_geometry_efficiency/20261127/scene_cache/check_final_identity.py`: pass; 57/57 source/binary/input/raw-output/control bindings and unchanged frozen G7 tracked planning sources.
- `python3 docs/status/evidence/capacity_geometry_efficiency/20261127/scene_cache/write_report.py`: completed report from final manifests.
- First transform fixture, asynchronous pause observation and wrong-relative-source corpus configure failures remain preserved; none was a timed native retry or live scored unit.

## Result

PASS for offline O4. Product commit `4dc7b23101b96751338c0080ab6f733c7748a76d`;
corpus test commit `2ab1b88358fb8f9243e45434f92ea11ae2455c2f`.

The pair2_old coordinator wall includes a pause while its native child continued
uninterrupted. Native-idle build window 1,035.479 s; no coordinator wall enters
the native timing gate. The 8 concurrent calls test direct native API isolation
with 10 s budgets, not wait-expired behavior or a strict queue deadline. Current
production services use the default callback group and single-threaded spin.
Archived seed collision parity does not cover every possible robot configuration;
RSS is a measured workload bound, not a universal allocation proof. No claim of
live capacity or success-rate improvement is made; final integration belongs to
root's claimed Q-20261127-1.

## Pointers

- `docs/agents/discuss/2026-11-27_1636_capacity-geometry-efficiency.md`
- `docs/plans/2026-11-27_capacity-geometry-efficiency-cleanup.md`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/scene_cache/REPORT.md`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/scene_cache/BENCHMARK_PLAN.md`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/scene_cache/CORPUS_PARITY_PLAN.md`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/scene_cache/benchmark_manifest.json`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/scene_cache/benchmark_summary.json`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/scene_cache/corpus_collision_parity_manifest.json`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/scene_cache/functional_controls_summary.json`
- `docs/status/evidence/capacity_geometry_efficiency/20261127/scene_cache/final_identity_check.json`

## Read-only dispatch review -- 2026-11-27T18:56:45.499468+08:00

Root requested a bounded review of current `contract/freeze.py`,
`verify_dispatch.py`, `case_gate.py`, G7 argv/profile equivalence and the O4
installed path. No new issue affecting this generation's safety or acceptance
was found. No gate, full hash walk, test, native replay or live run was executed.

- The isolated workspace HEAD is `6ca6abfb7f59bf5ce2736a12f3e8851d3dbc7ddd`.
  Build02 records that revision and its four native runtime digests equal the
  scene-cache product identity. This review compares recorded identities; root's
  engineering gate performs the actual final byte checks.
- Applying the exact freeze substitution to five old case argv and rehearsal
  leaves no old workspace, evaluation or contract runtime entry. All build
  receipts become `engineering/build02/manifest.json`.
- The four YAML profiles differ only in the relocated catalog path; referenced
  old/new catalog bytes agree. Budgets remain 1200/1200, placement/native/branch
  limits 32/64/32; mixed-case driver/owner limits remain 42000/43200 seconds.
- Install02 identifies the actual native executable at
  `/tmp/elfin-capacity-geometry-20261127/install-production/luggage_planning/lib/luggage_planning/grasp_local_check_node`.
  It, installed launch, and KDL configuration exist as files under this prefix.
  `readelf -d` shows no RPATH/RUNPATH to an older workspace. `run.sh` clears old
  overlay environment variables and sources this workspace's local setup.
- Freeze protects sources/install, profiles/catalogs, engineering evidence and
  the gate; verify binds revision, protected inputs, gate, live release and fresh
  rehearsal; case_gate executes only the adapted case after predecessor and
  resource checks. The model still loads from current package resources and
  creates one SnapshotToolIK instance in the single-threaded service entry.
- Actual dispatch bundle was not yet generated at review time; no freeze/live
  authorization is inferred from this review.
