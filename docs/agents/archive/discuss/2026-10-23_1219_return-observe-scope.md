# 2026-10-23 -- return-observe-scope

- status: done
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: subtask
- parent: PHASE2-20261022
- subtask: RETURN-OBSERVE-SCOPE
- depends_on: none
- revision: a9175a71
- generation: 1
- plan_revision: cf2dde14
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-10-23 12:19 -- codex/gpt-6

User-authorized scoped readiness for released unloaded return, immutable post-commit map collision snapshot, durable HOME evidence; behavioral tests and n=3 closure.

## Pointers

- `/tmp/elfin-master-pack-baseline-g3/docs/plans/RETURN_OBSERVE_SCOPE_20261023.md`

## Open

- User-authorized scoped readiness for released unloaded return, immutable post-commit map collision snapshot, durable HOME evidence; behavioral tests and n=3 closure.

## Claim -- eng/codex -- 2026-10-23 12:19 -- codex/gpt-6

- started_at: 2026-10-23T12:19:39+08:00
- claimed_generation: 1
- claimed_plan_revision: cf2dde14
- claimed_dependencies: none


## Progress -- eng/codex -- 2026-10-23 12:32 -- codex/gpt-6

Frozen implementation `4c359ed4`; 128 behavioral tests+6 subtests, build/source identity and startup-only rehearsal pass. Independent unloaded scope observes from startup; renewable placement lease uses epochs so old admitted work remains invalidated. New placement still checks full graph, fresh heartbeat required; restart and identity changes latch. This is the implementation of phase-specific lease meaning, not a lease-duration increase. Frozen n=3 live_01 started; preserve failure bundles before any follow-up.

## Progress -- eng/codex -- 2026-10-23 12:52 -- codex/gpt-6

live_01 on `4c359ed4`: 1 attempted/0 packed, 8 certified legs executed, release XY confirmed and verify passed, return-observe blocked by REQUIRED scene/motion/vacuum peer lease expiries (~2.04–2.06s), not placement. Exception evidence persisted; readiness scope snapshot missing due wrong driver handle, explicitly incomplete. All91 files212469232 bytes preserved and hashed in primary. Offline profile localizes repeated hull normalization in GT reference rasterization (68400 calls across two mapper constructions); do not infer exclusive lease cause. `57ac1606` caches unchanged GT hull per reference build, fixes runtime handle, captures bounded peer sequence/receive traces and debug/checkpoint timings; independent subscriber2048-row ring added to harness with capture-health gate. No-motion rehearsal3 iterations passes (~0.36s each, required source heartbeat receive gaps~0.25s), 137 tests+70 subtests pass. live_02 now frozen on `57ac1606`; same workload/thresholds, no gate relaxation.

## Progress -- eng/codex -- 2026-10-23 13:29 -- codex/gpt-6

live_02 on57ac1606:2attempted/1packed, third not attempted; first unloaded HOME succeeded. Second release reads XY11.234mm from stamp852907000000, BEFORE set_pose request852.915s/response852.917s. No claim of actual post-command offset. Raw release capture was omitted from launcher env; explicit incomplete manifest,96files318870503bytes copied/hash verified primary. Also found existing pack commit-after-HOME meant return used pre-box maprevision1; this did not meet post-commit freeze contract. `20d5206e` commits verify-anchored occupancy before HOME, reuses receipt after HOME, exports frozen snapshot request/digest, and gates kinematic confirmation by post-response stamp+receive time plus unchanged5mmXY within existing2s. `71143f9f` gives verified map commit its own actual mapper/driver readiness gate at both client/server, keeping placement full readiness for next placement. Final180core+70subtests and8mapper tests pass;4-package build and12loaded source hashes match. No-motion rehearsal02:3GT repeats READY, raw1702382bytes/10325poses decoded. live_03 frozen on71143f9f started; all configs/geometry/thresholds unchanged.

## Progress -- eng/codex -- 2026-10-23 13:40 -- codex/gpt-6

live_03 stopped before driver: URDF response absent90s, clock/camera healthy,0attempted/0scored. No-motion rehearsal03 then exposes plugin one-shot GetParameters hang and controller60s timeout (same documented pre-existing startup boundary); both bundles copied primary. Independent cross-process domain7 probe returns23248byte URDF3/3. ddc35211 adds bounded5s preflight request retries within90s and records attempts; does not bypass plugin/gain gate. Rehearsal04 passes gain,URDF,camera,3GT readiness and10325pose decode, but did not exercise retry branch. live_04 frozen onddc35211, driver entered first certified TRANSIT. No functional pass yet.
## Result -- eng/codex -- 2026-10-23 14:04 -- codex/gpt-6

- outcome: pass
- completed_at: 2026-10-23T14:04:03+08:00
- revision: e1da55436cd79e5020999d8a6417dc1e2ad05ce6
- tests: 180 core tests+70subtests and8mapper tests;4package build+12source hashes;live_04 n3 3/3 MAX_BOXES exit0 with postcommit map2/3/4 and causal release XY0m; clean teardown
- summary: Scoped unloaded HOME excludes placement readiness; verified occupancy commits before HOME under mapper/driver gate; new placement still requires full graph. Frozen ddc35211 n3 passes, evidence e1da5543 copied/hash verified primary.
- evidence: docs/status/evidence/occ_owner_b1/return_observe_scope_20261023/REPORT.md

