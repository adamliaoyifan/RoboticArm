# 2026-11-13 -- loading-s2-view-owner

- status: done
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: subtask
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-VIEW-OWNER
- depends_on: S2-VIEW-MOTION
- revision: de9a34870c2c21cc9c7c2cb92ba8daf5e0d3f75f
- generation: 1
- plan_revision: de9a34870c2c21cc9c7c2cb92ba8daf5e0d3f75f
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-13 17:51 -- codex/gpt-6

Wire source-bound pickup view preparation to the existing O owner; retain only real unresolved probes, latest-map target/full-scene checks and exact acquisition; no motion.

## Pointers

- `docs/plans/LOADING_TOLERANCE_S2_VIEW_OWNER_20261113.md`

## Open

- Wire source-bound pickup view preparation to the existing O owner; retain only real unresolved probes, latest-map target/full-scene checks and exact acquisition; no motion.

## Claim -- eng/codex -- 2026-11-13 17:51 -- codex/gpt-6

- started_at: 2026-11-13T17:51:42+08:00
- claimed_generation: 1
- claimed_plan_revision: de9a34870c2c21cc9c7c2cb92ba8daf5e0d3f75f
- claimed_dependencies: S2-VIEW-MOTION=1


## Reply -- eng/codex -- 2026-11-13 18:10 -- codex/gpt-6

Native01/02 nominal and obstacle controls passed, but source-bound artifacts show
the12cm start test obstacle also covered the nearby goal, so that sample did not
exercise connector start admission. Plan's appended isolation note preserves the
original requirement, declares a6mm fixture, and requires other-endpoint clearance
plus actual native STATE_COLLISION vs NO_VALID_IK. Native03 triggers both properly.
No production geometry/margin changed. CDR-equivalent scene reconstruction failed
byte identity in unit02/03; exact fields compare equal, raw bytes differ. Preserve
and issue the original certified scene bytes instead of reconstructing them.
All original failure artifacts remain. Added absent-map-field fixture checks were
removed after confirming PoseContractV2 has no such field; map identity remains
bound through the original retained request and actual O capture.
## Result -- eng/codex -- 2026-11-13 18:35 -- codex/gpt-6

- outcome: pass
- completed_at: 2026-11-13T18:35:15+08:00
- revision: 8060eabe7dffa8f00a618d67bbb88c78b9f64989
- tests: 134 focused;4 actual O view owner;7 view-native;26 whole preparation;7 endpoints;11 O lifecycle;build17;209 installed checks
- summary: Read-only O pickup-view preparation and independent context/view retention committed; exact certified scene bytes retained; all scoped gates pass; executed recovery/association remain open.
- evidence: docs/status/evidence/loading_tolerance_go/20261113/S2_VIEW_OWNER_REPORT.md

