# 2026-10-14 -- BASELINE G2 offline final review

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

The two final frozen-request offline successes at `9ed7f9630d60406d1a8720058715ab4664c90fad`
support G2-3. This review does not approve online placement, reliability, n=3,
S6/S7, or integration into master. No new blocking runtime defect was established
in the reviewed repairs. Full plan acceptance still needs the original G2-2
all-portals-rejected behavioral case; the existing legacy occupancy test does not
exercise that boundary. One provenance reference also needs correction.

The owner's recorded pass remains unchanged. This note records the review caveat,
not a new generation, expanded experiment, or lifecycle rewrite.

## Findings

### P2: The all-portals-rejected case is not demonstrated by the cited test

`src/luggage_planning/test/test_occupancy_place_paths.py:158` creates occupancy
sweeps and calls `select_trajectory`. It does not exercise production
RouteProducer/GraphRoutePlanner with AnchorPayloadGate rejecting every allowed
carrying portal. Successful final runs do not demonstrate that negative path.

Close this original G2-2 row with a focused offline behavioral test, or identify
an existing exact trace that demonstrates it: all allowed portals, including
registered continuation alternatives, are rejected; invalid targets cause zero
MoveGroup submissions; the search ends finitely with a structured unresolved
reason, not BIN_FULL or physical impossibility. No new simulation is needed for
this closure. Record the test revision and whether runtime files changed; do not
attribute the current final-run evidence to a different runtime revision.

### P3: Slot-794 replay source points to an overwritten logical run name

`diagnostic/cert_replay_794/replay.json` still names `final_run02` as its source.
That directory now contains a successful slot-793 run. The failed replay's scene
digest `b900cad1c35fd372981a64f0a871708c0a8b965aad2c90768f3e9fb599c11178`
matches `superseded_final_run02_0c8a470/cert_capture/cert_response.json`.
Correct the provenance pointer and identify the exact request artifact/hash;
preserve both old failure and new successes. This is an evidence-reference issue,
not evidence that the new final run failed.

## Verified Results

- The G2 worktree is clean. Final evidence names commit `9ed7f96`, the same
  frozen 828-slot request hash, graph mode, and the unchanged final gates.
- Both final responses report all eight motion legs valid: portal transit,
  traverse, insert, descend, three retreat legs, and return.
- Search times are 39.373 s and 56.7434 s. Certify stage times are about 0.786 s
  and 0.701 s; actual certification service times are 0.408 s and 0.388 s.
  Both satisfy the 60 s search and 2 s final certification gates.
- Reviewed repairs bind checker lifetime to its captured scene, include mesh
  geometry and ACM defaults in the digest, and constrain retreat twins to the
  actual entry chain and equivalent TCP orientation.
- The old slot-794 replay establishes valid planner knots but a colliding
  interpolated sample between knots 11 and 12. It does not by itself prove why
  interpolation differs from the planner-validated path. Densification is not
  a standalone collision proof; the new interpolation check and final
  certification remain necessary.
- The new per-edge interpolation precheck has a separate service budget from
  final route certification. Do not describe every validation call as having
  the final 2 s budget. The final acceptance responses above remain within 2 s.

## Verification

Read-only source/evidence review and focused tests in the G2 worktree:

```sh
source scripts/g2/g2_env.sh
python3 -m pytest -q -p no:cacheprovider \
  src/luggage_planning/test/test_anchor_payload_gate.py \
  src/luggage_planning/test/test_portal_capture_boundary.py \
  tests/st09_parallel/I/test_portal_submission_capture.py
```

Result: 23 passed in 0.51 s. Full regression, install hashing, MoveIt and cold-reset
runs were not independently repeated in this review. The reported 14 baseline
and 14 final failing test IDs remain owner evidence; the suite is not all green.
No merge, product change, simulator, or service launch was performed.

## Next Boundary

Close the single original negative-case coverage gap and fix the provenance
reference before treating the entire G2 plan as review-complete. Do not start an
unbudgeted slot sweep or reopen TF, Atlas, policy learning, or safety thresholds.
Online integration remains a separately authorized task after offline closure.

## Pointers

- `docs/plans/master_pack_baseline_g2_portal_payload.md`
- `docs/agents/discuss/2026-10-13_2104_master-pack-baseline-g2-portal-payload.md`
- `docs/status/evidence/master_pack_recovery/2026-10-13_g2/verdict.md`
- `docs/status/evidence/master_pack_recovery/2026-10-13_g2/summary.json`
- `docs/status/evidence/master_pack_recovery/2026-10-13_g2/diagnostic/cert_replay_794/replay.json`
- `docs/agents/reviews/2026-10-14_0952_baseline-g2-progress-review.md`
