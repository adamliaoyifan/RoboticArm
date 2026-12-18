# Claude Code

Follow [AGENTS.md](AGENTS.md). Product behavior is
`docs/architecture/README.md`.

## Token discipline

Every turn re-sends accumulated history, so each large tool result is paid
for again on every later turn. Cap what each call adds:

- Test and build output stays out of the transcript. Run
  `pytest -q --tb=line 2>&1 | tail -40`. For colcon, pipe through
  `2>&1 | grep -E "Failed|error|Summary" | tail -40`. Full logs go under
  `docs/status/evidence/` when a run must keep them. Show only the digest.
- Do not whole-read a source over 2,000 lines. Search first, then read the
  relevant range.

## Skill routing

When the user's request matches an available skill, follow that skill.
When in doubt, follow the skill.

- Product ideas go to office hours.
- Bugs go to investigate.
- Docs, commit messages, and PR text follow technical writing.
