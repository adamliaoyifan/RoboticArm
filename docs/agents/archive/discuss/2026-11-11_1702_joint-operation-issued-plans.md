# 2026-11-11 -- Owner-issued operation plan liveness

- status: done
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: subtask
- parent: MOVEIT-ATLAS-JOINT-PLAN-20261111
- subtask: ST-4-ISSUANCE
- depends_on: ST-4-REVALIDATE
- revision: 9c93c8ffbe3cd4241d7d55b47d24164e75d95fed
- generation: 1
- plan_revision: 489aedfc
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-11 16:58 -- codex/gpt-6

ST4 prerequisite: retain only owner-issued completed plans after successful final response capture; expose read-only exact-plan liveness check. Bound memory by explicit count, bytes and monotonic lifetime; checks never renew lifetime. Restart, expiry, eviction, successful replacement and changed identity/digest/certificate must refuse. No execution, source-validity assertion or collision-proof reuse. Deterministic pure and actual prepare/check RPC tests, all named positives pass and negatives refuse, one execution per case; aggregate AND measures behavior, not robot reliability. Preserve boundary/source/log failure evidence; certify original prepare regression and isolated generated-interface build.

Resource defaults are 16 retained plans, 16MiB canonical payload, 300s monotonic lifetime, all explicit node parameters. They bound retention rather than replace source/scene/attachment freshness. Capacity eviction never authorizes motion: liveness becomes false. Successful newer plan for the same request/box retires its predecessor. Expired and evicted entries may not be renewed by checking. No production execution adoption is claimed by this prerequisite.

## Pointers

- `docs/plans/MOVEIT_ATLAS_JOINT_PLAN_EXECUTION_20261111.md`
- `docs/architecture/production_orchestration.md`

## Open

- ST4 prerequisite: retain only owner-issued completed plans after successful final response capture; expose read-only exact-plan liveness check. Bound memory by explicit count, bytes and monotonic lifetime; checks never renew lifetime. Restart, expiry, eviction, successful replacement and changed identity/digest/certificate must refuse. No execution, source-validity assertion or collision-proof reuse. Deterministic pure and actual prepare/check RPC tests, all named positives pass and negatives refuse, one execution per case; aggregate AND measures behavior, not robot reliability. Preserve boundary/source/log failure evidence; certify original prepare regression and isolated generated-interface build.
## Claim -- eng/codex -- 2026-11-11 16:59 -- codex/gpt-6

- started_at: 2026-11-11T16:59:11+08:00
- claimed_generation: 1
- claimed_plan_revision: 489aedfc
- claimed_dependencies: ST-4-REVALIDATE=1


## Reply -- eng/codex -- 2026-11-11 17:06 -- codex/gpt-6

Frozen native gate: actual generated prepare/check RPC with synthetic measured domain, confirmed surface and full native model; no execution. One execution of 11 named native cases plus existing 15 prepare cases and 16 pure units; all positives must pass, all negative mutations refuse. This deterministic AND is functional discrimination, not a robot success-rate sample. A missing native invocation or incomplete capture is `not_evaluated`, never deployment-qualified.

| Boundary | Trace / trigger | Durable payload | Window / limit | Replay |
|---|---|---|---|---|
| Source and prepare | each case, any failure | native model/params, observed quality samples, surface/volume/domain/joints, original prepare CDR and response | one fixture / 256 MiB | frozen pytest source plus original model/CDR |
| Issuance/check | each check or publication failure | request/response CDR, candidate before capture failure, source hashes, case IDs and test log | exact case / 256 MiB total | generated CheckPreparedOperationV2 deserialize + frozen test |
| Native and teardown | all invoked boundaries, any backend failure | existing native request/response CDR, logs, domain 175, process teardown manifest | exact fixture / same budget | original native binary and source model |

Retain each failed run separately before fixes; no overwriting. Final gate records dirty state, source/executable hashes, capture size and completeness. Capture overhead is diagnostic, not clean planning-latency evidence. Preserve first CLI build-argument failure separately; it started no fixture and consumes no product sample.
## Result -- eng/codex -- 2026-11-11 17:16 -- codex/gpt-6

- outcome: pass
- completed_at: 2026-11-11T17:16:56+08:00
- revision: 52a6b6d55db5507df94048e9e7bfea7765f25485
- tests: 28 passed (11 native and 17 pure); prepare/binding regression 23 passed; generated interfaces, isolated native/perception installs and installed module import/byte equality passed.
- summary: Preparation-owned bounded issuance and exact read-only liveness RPC complete; actual production execution remains open.
- evidence: docs/status/evidence/moveit_atlas_joint_plan/g1/ST-4-ISSUANCE/native_04/summary.json

