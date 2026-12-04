# 2026-11-13 -- Claude upper-layer continuation: UPPER-PRIOR

- status: done
- to_role: eng
- to_agent: claude
- to_model: glm-5.3
- kind: subtask
- parent: ULD-UPPER-LAYER-20261110
- subtask: UPPER-PRIOR
- depends_on: none
- revision: 94fdcfc12eb8a891672e8136ec242d93da7d7eb8
- generation: 1
- plan_revision: 94fdcfc12eb8a891672e8136ec242d93da7d7eb8
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-13 09:22 -- codex/gpt-6

User-authorized continuation; owner eng/claude, model glm-5.3 resolved from current local Claude settings (opus alias -> glm-5.3[1m]), not stale RUNTIME. Record actual model/context on Claim. If model changed, follow higher-generation rerouting before claiming; do not fake model identity.

Authoritative sole plan: /tmp/elfin_uld_upper_layer_g1/docs/plans/ULD_UPPER_LAYER_V1.md, frozen plan commit 94fdcfc12eb8a891672e8136ec242d93da7d7eb8. Read section20 first, specifically 20.1–20.3 and20.6; earlier sections are history where superseded. All inputs, workload, metrics, commands/procedures, repetition/aggregation, bounded failure artifacts, and revision/dirty rules are in section20. Keep formal MOTION-PHYSICS G12 generation2 open; this is a separate child lineage, not a replacement or a release certification.

Acceptance: All section20.3 behavioral gates, existing/full added unit tests, source-derived height checks, stale identity/fallback/fixed attachment/runtime config/duration behaviors pass. No source-string tests.

Worktree /tmp/elfin_uld_upper_layer_g1; branch research/uld-upper-layer-g1. Source baseline577fda2d plus plan-only commit94fdcfc12eb8a891672e8136ec242d93da7d7eb8; dependency implementation commits must be explicit and recorded before testing. Historical cleanup deletions are intentional, remain unstaged, never restore or commit wholesale. Only one worktree plan, zero evidence files. All coordination/evidence in primary workspace. Evidence root docs/status/evidence/uld_upper_layer_v1/claude_prior_size_g1/ with core/eval/physics units; preserve failed cases before teardown or rerun.

Before code edits claim this exact thread with scripts/agent_start.sh --thread <this filename> --role eng --agent claude --model glm-5.3 --cli claude-code (run in primary or set AGENT_COORD_ROOT to primary). Implement/test/fix/commit end to end, update role note and sole plan, close via agent_complete.sh with exact passing commit and evidence. Do not hand routine tests to another agent. Dependent tasks cannot claim until dependencies have matching done/Result/pass; task bodies do not authorize bypass. No simulators launched by this dispatch. Only one simulator stack; inspect ownership, queue if busy, preserve failures before cleanup, stop only owned processes.

Read-only source catalogue: docs/status/evidence/uld_upper_layer_v1/posture_prior_g12_01/REPORT.md and catalogue.json/geometry.json/atlas_index.json. Nine records=8 nominal-only plus1 historical physics case; no new physics certified. Cold-start, false seed matches and frame differences cannot change OCC/confirmed grasp or skip current full-path checks.

This is asynchronous file dispatch. No live Claude session or implementation start is established by the mailbox row. Claim/result events are authoritative.


## Pointers

- `/tmp/elfin_uld_upper_layer_g1/docs/plans/ULD_UPPER_LAYER_V1.md`
- `docs/status/evidence/uld_upper_layer_v1/posture_prior_g12_01/REPORT.md`

## Open

- Implement read-only upper placement geometry/IK prior and runtime admission; plan section20.3.

## Claim -- eng/claude -- 2026-11-13 09:57 -- claude-code/glm-5.3

- started_at: 2026-11-13T09:57:49+08:00
- claimed_generation: 1
- claimed_plan_revision: 94fdcfc12eb8a891672e8136ec242d93da7d7eb8
- claimed_dependencies: none

## Result -- eng/claude -- 2026-11-13 10:31 -- claude-code/glm-5.3

- outcome: pass
- completed_at: 2026-11-13T10:31:26+08:00
- revision: c4effd09a4fc67b35bcc57592b80b9f42964f4c1
- tests: test_upper_prior 18/18; full research suite 260/260 OK (242 pre-existing + 18 new)
- summary: Read-only UpperPlacementPrior implemented and wired behind prior_enabled (default off, disabled path identical). Geometry windows recompute from source (archive delta 0.000mm); necessary ceiling rejection only for confirmed-attachment candidates fully under the footprint; archived templates stay seed_only with runtime support/duration re-admission (65mm COM margin flips at 80mm; 1267.337s flips only duration at 1400s); atlas neighborhood seeds after joint-XML signature match. Plan 20.3 gates pass; no simulator launched; G12 gen2 untouched.
- evidence: docs/status/evidence/uld_upper_layer_v1/claude_prior_size_g1/core/REPORT.md
- evidence: docs/status/evidence/uld_upper_layer_v1/claude_prior_size_g1/core/prior_query_live_request.json
- evidence: docs/status/evidence/uld_upper_layer_v1/claude_prior_size_g1/core/test_suite_full.log

