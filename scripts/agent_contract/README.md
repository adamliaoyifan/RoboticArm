# Agent document migration and checks

The official gate remains `bash scripts/check_agent_contract.sh`. Existing WF1
calls it for changes under docs/agents. Required headings and metadata are
checked by `check_notes.py`, shared by the global gate and scoped diagnostics:

```bash
bash scripts/check_agent_contract.sh --notes-json docs/agents/eng/NOTE.md
python3 -m unittest discover -s scripts/agent_contract -p 'test_*.py' -v
```

Scoped diagnostics do not certify the mailbox or product. Preserve original
inputs before repair. Never derive lifecycle/owner facts from the repairing
agent, neighboring notes, file mtimes or commit timestamps. The 2026-11-17
historical registry is closed to new work; see FORMAT section 15. The registry
(`imports.json`, `baseline.json`, `findings.json`, `originals/`) is tracked in
`registry/agent_contract_repair_20261117/`; the migration plan and run logs stay
with the local evidence.

`migrate.py` consumes a reviewed `agent-document-migration-v1` JSON plan with
entries containing `old_path`, `new_path`, `before_sha256`, and `after_text`.
It defaults to preview and validates all input digests and target collisions
before writing. Paths must be relative Markdown files within the root. The
preview and apply use the same checks; repeated application accepts only
already matching after-bytes or still matching before-bytes, permitting safe
resume after interruption. It is not a multi-file atomic transaction. Each
file replacement is atomic, cooperating mailbox writers share its lock, and
pre-existing target paths are never overwritten by a rename. Noncooperating
editors must not edit the affected documents during application; compare
retained digests and inspect the final diff before committing.

```bash
python3 scripts/agent_contract/migrate.py --plan docs/status/evidence/agent_contract_repair/20261117/migration.json
python3 scripts/agent_contract/migrate.py --plan docs/status/evidence/agent_contract_repair/20261117/migration.json --apply
```

Do not reapply the frozen plan after subsequent legitimate edits. Generate a
new reviewed plan rather than resetting changed documents to old after-bytes.
