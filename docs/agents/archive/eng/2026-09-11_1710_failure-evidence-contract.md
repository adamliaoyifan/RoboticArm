# 2026-09-11 -- Detailed acceptance and failure evidence contract

- role: eng
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Made decision-complete acceptance criteria and durable intermediate failure
data mandatory for plans and experimental work. Unified perception and
planning capture under a tiered policy whose default unit is a failed case at
pipeline boundaries within a bounded trigger window. Lightweight boundary
traces remain always on; replay payloads are failure-triggered; deep module
internals are enabled only after earlier evidence localizes the suspect.

## Pointers

- `AGENTS.md`
- `docs/agents/README.md`
- `docs/agents/FORMAT.md`
- `.cursor/rules/sim-lifecycle.mdc`
- `.cursor/rules/debug-evidence.mdc`
