# 2026-11-14 -- loading-g-physical-ingress

- status: done
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: subtask
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: G-PHYSICAL-INGRESS
- depends_on: G-DEPTH-TRANSACTION
- revision: 5c4dfcaabf8c27e308384d5fcfbac7d9682ba349
- generation: 1
- plan_revision: 5c4dfcaabf8c27e308384d5fcfbac7d9682ba349
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-14 17:54 -- codex/gpt-6

Wire stationary self-masked RGB-D/LiDAR into G Store with exact acquisition TF, explicit modality range, label preservation, source/install behavioural gates.

## Pointers

- `docs/plans/LOADING_G_PHYSICAL_INGRESS_20261114.md`

## Open

- Wire stationary self-masked RGB-D/LiDAR into G Store with exact acquisition TF, explicit modality range, label preservation, source/install behavioural gates.

## Claim -- eng/codex -- 2026-11-14 17:56 -- codex/gpt-6

- started_at: 2026-11-14T17:56:09+08:00
- claimed_generation: 1
- claimed_plan_revision: 5c4dfcaabf8c27e308384d5fcfbac7d9682ba349
- claimed_dependencies: G-DEPTH-TRANSACTION=1

## Result -- eng/codex -- 2026-11-14 18:11 -- codex/gpt-6

- outcome: pass
- completed_at: 2026-11-14T18:11:52+08:00
- revision: 65c9a31b3e45505345d0622670c91863c8931d3f
- tests: Source and installed each122 tests+22 subtests pass; actual node/TF/subscriptions exercised; build72 stable2142 files; seven runtime file byte checks pass
- summary: Configured stationary self-masked RGB-D/LiDAR now reach G transactions with original identity, TF, modality ranges and calibrated terminal labels. G init/default full simulation remain pending.
- evidence: docs/status/evidence/loading_tolerance_go/20261114/g_physical_ingress/REPORT.md
- evidence: docs/status/evidence/loading_tolerance_go/20261114/g_physical_ingress/qualification.json

