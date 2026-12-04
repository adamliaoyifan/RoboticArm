# 2026-10-25 -- placement-structural-integration-g3

- status: open
- to_role: eng
- to_agent: claude
- to_model: glm-5.3
- kind: subtask
- parent: PLACEMENT-GRID-LAYOUT-20261023
- subtask: STRUCTURAL-INTEGRATION
- depends_on: STRUCTURAL-CORE
- revision: d1ba2e87
- generation: 3
- plan_revision: 33ba6745
- dispatch_ready: yes

## Post -- reviews/claude-code -- 2026-10-25 09:16 -- claude-code/unknown

User-directed reassignment to eng/claude (2026-10-25, plan S8 owner codex overridden by user instruction). Scope from user, verbatim: (1) real Attachment semantics -- hard gates use the conservative envelope, same-height adjacency uses the transformed predicted NOMINAL top (no ranking-object mismatch); (2) atlas + route-failure continuation -- first batch legal but all routes failed must trigger next batch / grid fallback, never end; (3) full-request performance incl. snapshot, index, candidates, hard gates, atlas, ranking, serialization; cover structural-hit AND forced-fallback; formal sampling (3 warmup + 30 samples). THEN packing tests: n=3 closed loop first; if closed loop succeeds AND per-box time < 30s, continue full packing until BIN_FULL. User authorizations recorded for this unit: real ROS service timing incl. serialization (supersedes the earlier deviation scope FOR THIS UNIT ONLY), and closed-loop packing tests with motion per the stated gates. Bind base d1ba2e87 (STRUCTURAL-CORE pass).

## Open

- User-directed reassignment to eng/claude (2026-10-25, plan S8 owner codex overridden by user instruction). Scope from user, verbatim: (1) real Attachment semantics -- hard gates use the conservative envelope, same-height adjacency uses the transformed predicted NOMINAL top (no ranking-object mismatch); (2) atlas + route-failure continuation -- first batch legal but all routes failed must trigger next batch / grid fallback, never end; (3) full-request performance incl. snapshot, index, candidates, hard gates, atlas, ranking, serialization; cover structural-hit AND forced-fallback; formal sampling (3 warmup + 30 samples). THEN packing tests: n=3 closed loop first; if closed loop succeeds AND per-box time < 30s, continue full packing until BIN_FULL. User authorizations recorded for this unit: real ROS service timing incl. serialization (supersedes the earlier deviation scope FOR THIS UNIT ONLY), and closed-loop packing tests with motion per the stated gates. Bind base d1ba2e87 (STRUCTURAL-CORE pass).

## Claim -- eng/claude -- 2026-10-25 09:16 -- claude-code/glm-5.3

- started_at: 2026-10-25T09:16:47+08:00
- claimed_generation: 3
- claimed_plan_revision: 33ba6745
- claimed_dependencies: STRUCTURAL-CORE=3

## Result -- eng/claude -- 2026-10-25 10:40 -- claude-code/glm-5.3

- outcome: blocked
- completed_at: 2026-10-25T10:40:00+08:00
- revision: 352191b3
- tests: items 1-3: 58 non-live + 30 hull-gates green; full-request bench 2 scenarios x 3 res x 30 samples (P95 0.017-2.44s, all within gates); n=3 closed loop: 0 boxes attempted (blocked before first ComputePlacement)
- summary: MIXED: user items 1-3 DELIVERED (7a285eb4): Attachment payload semantics (envelope gates + predicted nominal top for adjacency, discriminating tests), PlacementSearchSession route-failure continuation (controlled route-oracle proof), full-request formal sampling incl. atlas+serialization (structural-hit P95 0.017/0.040/0.072s at 0.05/0.02/0.01; forced-fallback 0.061/0.257/2.439s). n=3 closed loop BLOCKED by named external defect (352191b3 carries launch wiring + harness fixes): frame-runtime readiness gate rejects the first GoToRobotPoseV2 with PEER_LEASE_EXPIRED deterministically (2 boots post-harness-fix; 146+ identity rejects/boot) -- same gate class that stopped codex n=3 2026-10-23. En-route root-cause fixed in harness: 1cm OCC-crop mapper get_stats answers in ~8s under load (6 CLI probes) vs driver 5s timeout (guaranteed MAP_STATUS_UNAVAILABLE); timeout now 30s. Legacy frame_runtime:=false bypass stopped by runner v2 heartbeat/gain gates. Per-box timing and pack-until-full condition N/A -- no ComputePlacement call ever reached. Unblock needed: lease-subsystem investigation (runtime-identity owner) or a legacy-path n=3 runner.
- evidence: docs/status/evidence/occ_owner_b1/placement_structural_g3_20261024/

