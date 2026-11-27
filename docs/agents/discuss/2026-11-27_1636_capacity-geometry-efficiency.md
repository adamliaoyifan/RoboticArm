# 2026-11-27 -- capacity-geometry-efficiency

- status: open
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: integration
- parent: CAPACITY-GEOMETRY-20261127
- subtask: O1-O6
- depends_on: none
- revision: 4d6571200c663938f47903bb27e7f960d8e4f101
- generation: 1
- plan_revision: 44596440bf00bef58232c8f0c57556c11317a378
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-27 16:36 -- codex/gpt-6

Implement user-approved O1-O6 capacity geometry, scene reuse, exact prefilter, layout, evidence cleanup and same-owner acceptance; preserve historical results.

## Pointers

- `docs/plans/2026-11-27_capacity-geometry-efficiency-cleanup.md`

## Open

- Implement user-approved O1-O6 capacity geometry, scene reuse, exact prefilter, layout, evidence cleanup and same-owner acceptance; preserve historical results.

## Claim -- eng/codex -- 2026-11-27 16:36 -- codex/gpt-6

- started_at: 2026-11-27T16:36:34+08:00
- claimed_generation: 1
- claimed_plan_revision: 44596440bf00bef58232c8f0c57556c11317a378
- claimed_dependencies: none


## Reply -- eng/codex -- 2026-11-27 17:06 -- codex/gpt-6

O2 exact bound target prefilter and O4 scene-cache implementation committed;
O3 resolution-scale certified selection and runtime evidence integration tested.
O6 removed16,009 qualified files; retained compressed replay data gives23.743GiB
net file allocation recovery, current baseline/audits191,218 hashes unchanged.

O1 review found two distinct obligations. Global acquisition stamp does not date
individual free cells (native delayed-sensor counterexample reproduced). Existing
receipt interval can qualify freshness without a new IDL. It cannot establish the
sensor/TF spatial error bound needed to discard attachment uncertainty. Therefore
this generation records temporal qualification but keeps old static geometry;
automatic shrinking remains not_evaluated. No safety parameter changes.

Current native benchmark completes five predeclared alternating pairs before
freeze. No live/scored case has started. Overall objective remains open.

## Reply -- eng/codex -- 2026-11-27 19:14 -- codex/gpt-6

Five paired native runs and14,459 fixed-state collision controls complete.
Engineering gate02 passes seven checks after preserving and correcting two
judge identity-accounting failures (parameterized test selection;128 indexed
prefilter rows contain127 unique calls/18 unique positive witnesses).
Isolated6ca6abfb build/install305 and870 installed tests pass. Freeze contains
7,611 protected files; bundleb78c433927ec1f137e62313b82146775d00019965735fd58722a44448251f4e3.
Fresh rehearsal1/1 STARTUP_READY32.58s, capture complete, zero residuals. User-
authorized same-owner review and post-freeze audit pass; single-box→original3
ladder running. No external handoff, scored retry or safety-bound change.
## Result -- eng/codex -- 2026-11-27 23:21 -- codex/gpt-6

- outcome: blocked
- completed_at: 2026-11-27T23:21:04+08:00
- revision: c407da4e
- tests: Frozen install305/870 tests; five paired native runs and14459 collision controls; scene-copy17 packages/install305/106 tests/74 isolated imports; five scored cases once.
- summary: Frozen five-case execution complete: coverage1=1, original3=3, mixed=3/1/2; capacity target4/1/4 not met. All capture/timing complete, zero residuals,7611 protected hashes pass. Scene-copy repair installed verification passes; no scored retry or safety relaxation.
- evidence: docs/status/evidence/capacity_geometry_efficiency/20261127/REPORT.md

