# 2026-11-20 -- g5-offline-diagnosis-claude-g1

- status: done
- to_role: test
- to_agent: claude
- to_model: glm-5.3
- kind: subtask
- parent: PACKING-SEARCH-20261119
- subtask: G5-DIAGNOSIS
- depends_on: G5-CAPTURE
- revision: 9d82b2280e71ebe6179d25e02c78bf55400b77cc
- generation: 1
- plan_revision: b8308d09aab255e7120187db6f0ffb85bc3ddaf2
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-20 15:49 -- codex/gpt-6

Offline D1-D4 only, 2h/2GiB: verify7560 hashes before/after; trace archived g5 sensor-to-integration failure; audit pre/post windows and clock domains; independently verify106 installed tests/283 checks; report missing inputs. No product edits, Gazebo, scored cases, extra views or reruns; preserve all historical verdicts.

## Pointers

- `docs/plans/G5_CAPTURE_REPAIR_AND_DIAGNOSIS_20261120.md`
- `docs/status/evidence/g5_capture_repair/20261120/REPORT.md`
- `docs/status/evidence/g5_capture_repair/20261120/diagnostic_inputs.sha256`
- `docs/status/evidence/g4_evidence_acceptance/20261120/claude_eval/REPORT.md`

## Open

- Offline D1-D4 only, 2h/2GiB: verify7560 hashes before/after; trace archived g5 sensor-to-integration failure; audit pre/post windows and clock domains; independently verify106 installed tests/283 checks; report missing inputs. No product edits, Gazebo, scored cases, extra views or reruns; preserve all historical verdicts.

## Claim -- test/claude -- 2026-11-20 15:56 -- claude-code/glm-5.3

- started_at: 2026-11-20T15:56:28+08:00
- claimed_generation: 1
- claimed_plan_revision: b8308d09aab255e7120187db6f0ffb85bc3ddaf2
- claimed_dependencies: G5-CAPTURE=1

## Result -- test/claude -- 2026-11-20 16:05 -- claude-code/glm-5.3

- outcome: pass
- completed_at: 2026-11-20T16:05:18+08:00
- revision: 9d82b2280e71ebe6179d25e02c78bf55400b77cc
- tests: D1-D4 complete: pipeline edges counted (132 frames, 98 INTEGRATED receipts pre-check, mask healthy); first failing boundary=integration->domain with zero keys; root cause=view coverage via direct reconstruction (0/230400 points in ULD, camera looks down at pickup platform); D2 prehistory structurally capped 8.4s<10s, post 0.23-0.28s repaired path, RTF 0.341; D3 106 tests + 283/283 install pass with disclosed path typo correction; boundary-only fix diff; 7560 identity pre+post zero drift
- summary: D1 verdict complete: observation chain healthy end-to-end, 98 integrations before qualification; root cause VIEW COVERAGE (sole startup view observes pickup platform, 0/230400 points in ULD domain; state!=VALID sub-condition; causal confidence observed). D2 complete: pre-window structurally capped, post repaired, hold sufficient above RTF 0.2, reference_audit not-applicable. D3 pass: 106+283 verified, boundary-only diff. D4 delivered. Product unchanged; no live follow-up without new authorization
- evidence: docs/status/evidence/g5_capture_repair/20261120/claude_diag

