# 2026-11-14 -- loading-native-surface-origin

- status: done
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: subtask
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-NATIVE-SURFACE-ORIGIN
- depends_on: S2-SUPPORT-CONTACT-REVIEW
- revision: 98ad18f5003b4aa52db514588fd85a58bc0b04e7
- generation: 1
- plan_revision: 98ad18f5003b4aa52db514588fd85a58bc0b04e7
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-14 03:17 -- codex/gpt-6

Fix declared native surface origin throughout selected support and solver edge/XY consumers; keep current support thresholds and source resolution

## Pointers

- `docs/plans/LOADING_NATIVE_SURFACE_ORIGIN_20261114.md`

## Open

- Fix declared native surface origin throughout selected support and solver edge/XY consumers; keep current support thresholds and source resolution

## Claim -- eng/codex -- 2026-11-14 03:18 -- codex/gpt-6

- started_at: 2026-11-14T03:18:05+08:00
- claimed_generation: 1
- claimed_plan_revision: 98ad18f5003b4aa52db514588fd85a58bc0b04e7
- claimed_dependencies: S2-SUPPORT-CONTACT-REVIEW=1

## Result -- eng/codex -- 2026-11-14 03:32 -- codex/gpt-6

- outcome: pass
- completed_at: 2026-11-14T03:32:56+08:00
- revision: 7ff68fa1ee701ed5027fa837241fee8d7a8c2973
- tests: 210 source/210 installed pass;232 install checks;34 leases/12 comparisons parity;2090 source hashes unchanged
- summary: Preserved declared native origin throughout support, candidate coordinates and boundary scans; no policy widening; original third-box tilt refusal persists
- evidence: docs/status/evidence/loading_tolerance_go/20261114/NATIVE_SURFACE_ORIGIN_REPORT.md

