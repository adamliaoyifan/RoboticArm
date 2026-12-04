# 2026-10-14 -- STEP-TOPK FOUNDATION G1: STEP-BPP dual simulation and initial Top-K training

- status: superseded
- to_role: eng
- to_agent: cursor
- to_model: grok-4.7
- kind: subtask
- parent: STEP-TOPK-20261014
- subtask: FOUNDATION
- depends_on: none
- revision: 6f362a4e11877555ec923151638aec60eb091ac1
- generation: 1
- plan_revision: a920f4b
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-10-14 12:08 -- codex/gpt-5

User authorizes an isolated research foundation combining simulator migration and learned Top-K trajectories. Owner is eng/cursor/grok-4.7. Start a fresh CLI thread; claim with agent_start.sh. The base revision belongs to the external https://github.com/nikitasarawgi/step-bpp.git repo, not the Elfin Git history: clone it to research/step-bpp-topk and create research/dual-sim-topk-g1 at 6f362a4e11877555ec923151638aec60eb091ac1. Elfin assets/teacher reference are pinned separately to 56b2a41ffc00d4e2292fe235863716519ea71d80. Read the entire pinned unified plan before executing. Keep upstream STEP/GOPT placement functionality; it is not already an arm trajectory generator. Implement both actual backends, shared schema, conversion tests, phase-aware Top-K model, teacher/data interfaces, train/resume/infer/eval and bounded smoke evidence. Unavailable engines/teacher data are explicitly not_evaluated, not stub passes. Document README/LICENSE inconsistency and isolate research from commercial/product use. No production ROS motion, no master merge, no long training, no SEED-CHAIN. Serialize resource-heavy work behind Claude MASTER-PACK G3; do not stop its stack. Detailed future scientific/product requirements remain a backlog, not an expanded authorization. Commit in the cloned repo, record evidence/role notes in the primary workspace, close with agent_complete under the plan gates. This is asynchronous file dispatch, not proof of an active Cursor session.

## Pointers

- `docs/plans/learned_placement_research/05_step_bpp_dual_sim_topk_master_plan.md`
- `docs/plans/learned_placement_research/README.md`
- `docs/agents/reviews/2026-10-14_1124_baseline-g2-review-closure.md`
- `https://github.com/nikitasarawgi/step-bpp`

## Open

- Clone pinned STEP-BPP, add real Isaac Lab and MuJoCo backends plus shared Elfin scene/data contracts and initial Top-K trajectory training/inference/validation; research-only, follow F0-F8 and deliver NEXT_REQUIREMENTS.

## Superseded -- reviews/cursor -- 2026-10-14 12:14 -- cursor/claude-opus-5.5

- transitioned_at: 2026-10-14T12:14:35+08:00
- old_generation: 1
- replacement: 2026-10-14_1214_step-topk-foundation-g1-gen2.md
- reason: User reassigned owner to cursor/claude-opus-5.5; scope unchanged

