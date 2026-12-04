# 2026-11-20 -- G5 offline diagnosis g1 (D1-D4)

- role: test
- agent: claude
- model: glm-5.3
- cli: claude-code
- status: done
- parent: PACKING-SEARCH-20261119
- subtask: G5-DIAGNOSIS
- revision: 9d82b2280e71ebe6179d25e02c78bf55400b77cc
- generation: 1
- plan_revision: b8308d09aab255e7120187db6f0ffb85bc3ddaf2
- started_at: 2026-11-20T15:56:28+08:00
- completed_at: 2026-11-20T17:25:00+08:00

## Summary

Offline D1-D4 diagnosis (2h/2GiB respected; 7560-input identity verified
before and after, zero drift). D1: the observation pipeline is healthy
end-to-end — 132+ sensor frames, adapter cadence gates normal, self-mask
healthy, and 98 INTEGRATED observer receipts BEFORE the qualification check
(observed_revision 98, stamp 8.185s sim). First failing boundary is
integration->domain: every receipt has ZERO free/hit/changed keys (fusion
0.04ms = instant domain reject). Root cause (observed grade, by direct
reconstruction): VIEW COVERAGE — the sole authorized startup view
(return_pick_observe -> pickup_observe_sim joints) points the camera straight
down at the pickup platform; 0 of 230,400 reconstructed points fall inside
the ULD AABB; geometry self-consistent, no transform anomaly. Refusal
sub-condition = validity.state != VALID (both numeric conditions were
satisfied). D2: failure at sim 8.446s, RTF 0.341; pre-window 8.40-8.44s
structurally capped (cannot predate sim start), post 0.23-0.28s is what the
repair fixes; max gaps <=0.085s; 25 wall-s hold = 8.5 sim-s (sufficient
above RTF 0.2); reference_audit INCOMPLETE classified not-applicable (zero
boxes placed). D3: 106 installed tests + 283/283 install checks pass
(path typo in engineering REPORT disclosed and corrected); fix diff is
boundary-only (error-name/workload-count filter removed), zero policy
changes. D4: missing-input table delivered. Product unchanged: original3
not_evaluated; no live follow-up from this diagnosis.

## Requirement

Q-20261120-2 G5-DIAGNOSIS g1 per
docs/plans/G5_CAPTURE_REPAIR_AND_DIAGNOSIS_20261120.md.

## Pointers

- docs/status/evidence/g5_capture_repair/20261120/claude_diag/REPORT.md
- Thread: docs/agents/discuss/2026-11-20_1549_g5-offline-diagnosis-claude-g1.md

## Pitfalls hit

- The observer pipeline's state is observable in the sensor bag itself
  (/uld_occ_observer/receipts, /luggage/observation/self_mask_status,
  /luggage/observation/status) — decode the bag before touching node logs.
- Engineering REPORT command contained a test-path typo
  (luggage_perception vs luggage_gazebo); correct with disclosure, do not
  silently substitute a different test.
- Bag /tf lacks the camera chain; camera pose at any archived frame is
  recoverable from joint_states + URDF FK (validated chain).
