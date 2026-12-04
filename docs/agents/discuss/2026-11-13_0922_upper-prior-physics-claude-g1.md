# 2026-11-13 -- Claude upper-layer continuation: UPPER-PRIOR-PHYSICS

- status: open
- to_role: eng
- to_agent: claude
- to_model: glm-5.3
- kind: integration
- parent: ULD-UPPER-LAYER-20261110
- subtask: UPPER-PRIOR-PHYSICS
- depends_on: UPPER-SIZE-EVAL
- revision: 94fdcfc12eb8a891672e8136ec242d93da7d7eb8
- generation: 1
- plan_revision: 94fdcfc12eb8a891672e8136ec242d93da7d7eb8
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-13 09:22 -- codex/gpt-6

User-authorized continuation; owner eng/claude, model glm-5.3 resolved from current local Claude settings (opus alias -> glm-5.3[1m]), not stale RUNTIME. Record actual model/context on Claim. If model changed, follow higher-generation rerouting before claiming; do not fake model identity.

Authoritative sole plan: /tmp/elfin_uld_upper_layer_g1/docs/plans/ULD_UPPER_LAYER_V1.md, frozen plan commit 94fdcfc12eb8a891672e8136ec242d93da7d7eb8. Read section20 first, specifically 20.1–20.2,20.5 and20.6; earlier sections are history where superseded. All inputs, workload, metrics, commands/procedures, repetition/aggregation, bounded failure artifacts, and revision/dirty rules are in section20. Keep formal MOTION-PHYSICS G12 generation2 open; this is a separate child lineage, not a replacement or a release certification.

Acceptance: Two actual nine-stage+stable-dwell cases pass current contact/collision/controller gates; final<=5mm/1deg; lower drift<=3mm/.5deg; support>=60%,COM>=20mm; detached box pose commands0; source audit and complete replay artifacts. Not formalG12.

Worktree /tmp/elfin_uld_upper_layer_g1; branch research/uld-upper-layer-g1. Source baseline577fda2d plus plan-only commit94fdcfc12eb8a891672e8136ec242d93da7d7eb8; dependency implementation commits must be explicit and recorded before testing. Historical cleanup deletions are intentional, remain unstaged, never restore or commit wholesale. Only one worktree plan, zero evidence files. All coordination/evidence in primary workspace. Evidence root docs/status/evidence/uld_upper_layer_v1/claude_prior_size_g1/ with core/eval/physics units; preserve failed cases before teardown or rerun.

Before code edits claim this exact thread with scripts/agent_start.sh --thread <this filename> --role eng --agent claude --model glm-5.3 --cli claude-code (run in primary or set AGENT_COORD_ROOT to primary). Implement/test/fix/commit end to end, update role note and sole plan, close via agent_complete.sh with exact passing commit and evidence. Do not hand routine tests to another agent. Dependent tasks cannot claim until dependencies have matching done/Result/pass; task bodies do not authorize bypass. No simulators launched by this dispatch. Only one simulator stack; inspect ownership, queue if busy, preserve failures before cleanup, stop only owned processes.

Read-only source catalogue: docs/status/evidence/uld_upper_layer_v1/posture_prior_g12_01/REPORT.md and catalogue.json/geometry.json/atlas_index.json. Nine records=8 nominal-only plus1 historical physics case; no new physics certified. Cold-start, false seed matches and frame differences cannot change OCC/confirmed grasp or skip current full-path checks.

This is asynchronous file dispatch. No live Claude session or implementation start is established by the mailbox row. Claim/result events are authoritative.


## Pointers

- `/tmp/elfin_uld_upper_layer_g1/docs/plans/ULD_UPPER_LAYER_V1.md`
- `docs/status/evidence/uld_upper_layer_v1/posture_prior_g12_01/REPORT.md`

## Open

- After size matrix passes, execute original plus one new size through real simulator controller/contact chain.

## Claim -- eng/claude -- 2026-11-13 20:21 -- claude-code/glm-5.3

- started_at: 2026-11-13T20:21:56+08:00
- claimed_generation: 1
- claimed_plan_revision: 94fdcfc12eb8a891672e8136ec242d93da7d7eb8
- claimed_dependencies: UPPER-SIZE-EVAL=1

