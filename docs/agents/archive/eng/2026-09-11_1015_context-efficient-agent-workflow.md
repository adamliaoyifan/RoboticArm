# 2026-09-11 -- Context-efficient agent workflow

- role: eng
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Updated the shared agent contract to isolate independent tasks, make consensus
optional, dispatch directly by owner/model, use bounded targeted retrieval, and
preserve revision, acceptance, verification, and commit evidence requirements.
Added an index-first entry point and aligned the scheduler dispatch prompt.

## Pointers

- `AGENTS.md`
- `docs/agents/INDEX.md`
- `docs/agents/README.md`
- `docs/agents/FORMAT.md`
- `scripts/agent_scheduler.py`
