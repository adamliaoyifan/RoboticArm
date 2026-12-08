# 2026-12-08 -- Unified one-millimetre collision policy

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Implemented and committed c522345ed on the active development branch, preserving concurrent dirty changes. Isolated implementation/build commit83efffb1f is patch-equivalent. Single description resource0.001m drives Python and generated C++; native prefilters, local paths/IK, legacy and experimental connectors, TOTG worker, full certification, certificate clearance consumer, known-cargo/occupied geometry and Drake/TrajOpt hard bounds use the policy. Architecture inventory explicitly distinguishes unknown/provenance/support/hull-domain constraints, which retain their separate contracts. Closed-hull containment remains a stricter admissibility constraint, not permission to leave the declared interior. No force-control mode was enabled.

Native checking retries shallow-contact pairs using conditional ACM callbacks, preserving other contacts and explicit support permissions. Truncated contacts cannot alone certify clearance; same-pair mixed-shape and other-pair deep collisions, invalid depth and empty evidence have negative controls. Full certification independently checks non-support pairs and collects only the designated support pair, so support/shallow contacts cannot mask an unreported deep contact.

## Verification

- Isolated three-package colcon build passed; primary installation not replaced because other agents have ongoing unrelated changes. Installed origin/resource/native hashes in installed_identity.json.
-108 focused installed Python controls passed (certification, target prefilter, volume/selected admission, tolerance and optimizer adapters). Initial python01 failure was the obsolete zero-clearance rejection expectation; updated to explicit shallow/deep boundary controls, original failure retained.
-9 native full-chain controls passed; one initially skipped connector case then explicitly executed and passed with both native binaries (native_connected.log).
-Native collision-policy executable passed: <=1mm numerical depth, >1mm/nonfinite refusal, shallow+deep pair, two shapes on one pair, explicit ACM preservation, legacy predicate and missing-contact fail-closed behavior.
-Five original failed full-route requests replayed unchanged (SHA-verified), all5 now all_valid=true; no execution authorization. Final-generation replay02 retained alongside first generation. No simulated or real motion, no whole-cycle latency or reliability claim.
-Current source patches applied without including or resetting others' dirty changes. git diff --cached --check passed. No remote push.

## Known boundaries

1mm is an intentional engineering penetration allowance, not measured sensor precision or experimentally qualified physical deformation. SAT and FCL are different representations; normalized known-box intersection checks share the threshold, while occupancy/provenance is never rewritten. Arbitrary optimizer convexification consistency remains its prior research limitation. Legacy observed-overlap default formerly one voxel is now1mm; explicit research overrides remain visible configuration choices. This change can be stricter than historical voxel allowance.

Existing126 state-cap failures were not replayed with this policy: five certification recoveries cannot prove their search cost disappears. Runtime primary install is still old until a coordinated rebuild/rollout; tested isolated install is under build/agent-worktrees/collision-policy-1mm-20261208/install. All spawned native replay/test nodes exited.

## Agent-contract audit

Global checker remains failing on14 pre-existing issues (after fixing this task's initial mailbox ID):
- reviews/2026-12-08_0945_problem12-and-stage3-three-box-closure.md: missing subtask.
- reviews/2026-12-07_2112_stage3-selfmask-perf-dispatch.md: missing subtask and Pointers.
- eng/2026-11-27_1706_capacity-geometry-integration.md: invalid/missing status.
- eng/2026-12-08_0745_box2-phase2.md: invalid/missing status.
- eng/2026-12-02_0040_optimizer-budget-progress.md: invalid/missing status and completed_at.
- eng/2026-11-26_0756_capacity-timing-protocol.md: missing role,status,agent,model,cli,Summary.
- discuss/2026-12-01_1700-placement-efficiency.md: filename convention.
Unrelated historical notes were not edited; no global contract pass claimed.

## Pointers

- `docs/architecture/collision_policy.md`
- `src/luggage_description/config/collision_penetration_tolerance_m.txt`
- `docs/status/evidence/collision_policy_1mm/20261208/`
- `docs/agents/discuss/2026-12-08_1640_collision-policy-1mm.md`
