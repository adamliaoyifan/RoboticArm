# 2026-11-21 -- G11 candidate coverage diagnosis (D0-D4)

- role: test
- agent: claude
- model: glm-5.3
- cli: claude-code
- status: done
- parent: PACKING-SEARCH-20261119
- subtask: G11-COVERAGE-DIAG
- revision: e038ab546a0b876fc855a5bcb1172b61dadc67ce
- generation: 1
- plan_revision: b8eed8f484a0002b621a7bf3f9eebc0db6d7c310
- started_at: 2026-11-21T18:37:39+08:00
- completed_at: 2026-11-21T19:45:00+08:00

## Summary

Offline read-only D0-D4 (4h/2M-call budget, 1,194,112 calls used). D0: dual
hash gates pass; dual-layer census honestly reported (archive 384 unique
release_envelope events = 320 outside_hull + 64 volume_unknown over 54
candidates vs response accounting 352 = 22x16; both kept). D1: method
qualified via official replay_record (3/3 controls incl. bytes-roundtrip
_decode fix); original parity 384/384 verdict+reason exact. D2: domain.json
frozen+hashed BEFORE any sweep: G=64 binding groups; 3 phase layers + the
production archive's own 3,584 solver-refined positions as a 4th family. D3:
full-domain sweep found ZERO accepted centers anywhere (reason distribution:
outside_hull 597,248 = 62%, volume_unknown-family 282,560 = 30%,
edge_occupied 76,320); attribution: production enumerated only x[-0.508,-0.247]
(17.4% of container length) but the full domain is also empty, so the narrow
enumeration lost nothing THIS snapshot. Verdict fields: execution complete,
replay qualified, parity matched, coverage complete, witness not_found
(within tested domain/bindings/phases only — no claim of observation
insufficiency or physical infeasibility), whole-motion not_evaluated.
Recommendations: widen observation coverage (30% volume_unknown), audit the
z/box-height joint assumption (62% outside_hull), record enumeration region
in accounting. No product edits, no sim, no scored runs; 3 failed script
attempts preserved; post hash gates 7525/7525 + input_manifest clean; 0
residuals.

## Requirement

Q-20261121-5 per docs/plans/G11_CANDIDATE_COVERAGE_DIAGNOSIS_20261121.md.

## Pointers

- docs/status/evidence/g11_candidate_coverage_diagnosis/20261121/claude_diag/REPORT.md
- Thread: docs/agents/discuss/2026-11-21_1831_g11-candidate-coverage-claude.md

## Pitfalls hit

- Archive round-trip requires the store's own _decode object hook
  (bytes<->base64): plain json.load yields dicts where the product expects
  bytes — TypeError at replay, not a data defect.
- Production solver positions are NOT on the OCC grid phase (mod 0.02
  varies) — sweeping only grid phases would silently miss the producer's
  actual candidate family; include archived positions as their own phase
  family.
- Tuple keys in Counter break json.dump — convert before serialization.
