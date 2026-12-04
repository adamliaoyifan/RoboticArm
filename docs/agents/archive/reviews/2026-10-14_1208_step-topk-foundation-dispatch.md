# 2026-10-14 -- Unified STEP-BPP dual-sim Top-K foundation dispatch

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

User requested a merged simulation/learning plan and assignment to Cursor.
Dispatched STEP-TOPK-20261014 / FOUNDATION G1 to eng/cursor/grok-4.7 as Q-20261014-2,
dispatch_ready=yes. Plan revision is `a920f4bd0a1549447da059c5a62461d05095b35c`.
This is asynchronous file dispatch, not a claim that Cursor is already running.

Upstream `git ls-remote` resolved main to
`6f362a4e11877555ec923151638aec60eb091ac1`; this external repository is the task base.
The separate Elfin reference is `56b2a41ffc00d4e2292fe235863716519ea71d80`.
The owner must clone upstream and commit adaptations there, leaving product branches
and Claude's G3 worktree untouched. No repo clone, training, installation or simulator
launch was performed by reviews; only upstream metadata/docs were inspected.

## Design and Scope

The upstream README describes item/orientation selection with a separate placement
module, not full arm-path generation. The plan retains that interface and adds shared
scene/observation/route contracts, actual MuJoCo and Isaac Lab backends, asset conversion
checks, teacher/data import, a small phase-aware conditional Top-K model and
train/resume/infer/validate/eval entry points.

G1 is a bounded framework demonstration, not an algorithm improvement or publication
claim. Backend mocks cannot pass runtime gates; unavailable platforms or real teacher
data must be reported not_evaluated. Future datasets, capacity, grasp optimization and
promotion requirements are a separate NEXT_REQUIREMENTS backlog.

The upstream MIT LICENSE and academic-only README statement are inconsistent. The
owner must preserve both and audit dependencies/assets; this plan does not resolve
commercial licensing. Research stays isolated; no automatic product incorporation.

## Verification and Resources

Plan includes F0-F8 positive/negative controls, exact smoke command interfaces,
minimum samples, loss/checkpoint/schema checks, per-backend geometry/contact/lifecycle
evidence and explicit not_evaluated outcomes. Source docs checked against upstream
README/LICENSE/config and official simulator documentation. Exact acceptance concerns
framework behavior, not scientific success or deployment reliability.

Physics/GPU work must queue behind Claude/Gazebo and other owners. Dependency installs
are isolated; large downloads or license acceptance need explicit approval. G1 has
bounded setup, engine/teacher and training budgets and a failure dump matrix.
The plan-only commit includes the merged plan and discussion index, no product code.

## Pointers

- `docs/plans/learned_placement_research/05_step_bpp_dual_sim_topk_master_plan.md`
- `docs/agents/discuss/2026-10-14_1208_step-topk-foundation-g1.md`
- `docs/plans/learned_placement_research/README.md`
- `https://github.com/nikitasarawgi/step-bpp/tree/6f362a4e11877555ec923151638aec60eb091ac1`
- `https://isaac-sim.github.io/IsaacLab/main/source/setup/installation/index.html`
- `https://mujoco.readthedocs.io/en/stable/python.html`
