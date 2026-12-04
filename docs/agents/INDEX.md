# Agent content index

Use this page to locate the minimum authoritative content needed for a task.
Do not preload every linked document.

| Need | Open only |
|---|---|
| Session startup and context limits | `docs/agents/README.md` → `Session start (every CLI)` and `Context and retrieval budget` |
| Task routing | matching output from `scripts/agent_poll_self.py --agent <agent> --model <model> --json`, then its single `docs/agents/discuss/<thread>.md` |
| Completed threads and role notes | `docs/agents/archive/README.md`; do not treat archived threads as open work |
| Thread/role-note schema | the relevant numbered section in `docs/agents/FORMAT.md` |
| Unified-task dispatch | `docs/agents/README.md` → `Unified task workflow` |
| Claims, completion, rework | `docs/agents/README.md` → `Freshness, rework, and cancellation`, then the assigned thread |
| Architecture constraints | `docs/architecture/README.md`, then only topic links relevant to the task |
| Real-scenario packing (no GT/catalog as perception) | `docs/architecture/real_scenario.md` |
| Placement stacking, scoring, occupancy | `docs/architecture/placement.md` |
| Simulation lifecycle | `.cursor/rules/sim-lifecycle.mdc`; inspect matching process/state only |
| Failure evidence and dump granularity | `.cursor/rules/debug-evidence.mdc`, then the plan's dump matrix and exact evidence pointer; for compact storage/archive/replay use `.agents/skills/elfin-evidence-storage/SKILL.md` |
| Merged branch closure | `.agents/skills/elfin-repo-closure/SKILL.md` once, after that branch is in `master` and its full chain passed; evidence bytes stay in `elfin-evidence-storage` |
| Recurring failure, runner/judge repair or retrospective | `docs/architecture/validation.md`; project skill `.agents/skills/elfin-regression-closure/SKILL.md` |
| Evidence | the exact `## Pointers` path and its summary/result file; do not list the whole evidence tree |
| Scheduler behavior | targeted functions in `scripts/agent_scheduler.py`, `scripts/agent_poll_self.py`, or lifecycle helper named by the task |

Retrieval defaults:

- Limit each tool response to 2,000–5,000 tokens.
- Prefer `rg -n` on explicit files, `sed -n` around a known heading, exact Git
  revisions, and bounded diffs.
- Never dump all of `OPEN.md`, a full branch history, or an evidence directory.
- Read an entire linked document only when its indexed scope is wholly relevant
  and targeted sections are insufficient.
