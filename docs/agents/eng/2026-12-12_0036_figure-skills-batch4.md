# 2026-12-12 -- Figure skills, batch 4

- role: eng
- agent: claude
- model: glm-5.4
- cli: claude-code
- status: done

## Summary

Batch 4 of the plan in `2026-12-12_0016_figure-audit-module.md` moved the campaign ledgers out of `elfin-container-figure`, brought the lessons of 2026-11-25 from agent memory into the skills, and removed three record counts that contradicted each other. Nothing in this repository changed. The skills live in `~/.claude/skills`.

## Changed

- `elfin-container-figure/SKILL.md` went from 471 lines to 372. The rehearsal-52 data sources, its verified numbers, its atlas numbers and its causal chain, and the terminal-box section of run 6ca6abfb moved to `references/campaigns.md`. Stubs keep the rules: one record is one binding, the funnel equals `branch_status_counts`, and a duration needs the name of its time base.
- `elfin-container-figure/references/campaigns.md` is new. It has 149 lines, and 125 of them moved without a change.
- `matplotlib-evidence-plot/SKILL.md` gained four lessons of 2026-11-25 that lived only in agent memory. The other two lessons of that date are checks in `scripts/figure_audit.py` since `abd4cfe8`.
- `elfin-container-figure/SKILL.md` gained the voxel key mapping.
- GEN8 counts. The rules said 295/295 against 36/295 and 327/327 against 58/327 for one containment check. Agent memory said 14 where the skill said 14/295 against 34/295 for the unexplained hull rejects. The records of 2026-11-19 are not on disk, so I could not check either count. The exact fractions are gone from the rules. The qualitative result holds for both counts and stays. The rule now asks for `verify_envelope_orientation` on the records being drawn.

## Verification

- The patch script asserted that every non-empty moved line is in the new file and that each moved block is gone from `SKILL.md`. The check caught the causal-chain block, which I had left out of the new file. Nothing was written before the check passed.
- `/usr/bin/python3 ~/.claude/skills/check_refs.py`: all referenced paths exist.
- `awk` found a blank line before every second-level heading of `elfin-container-figure/SKILL.md`.
- Not run: a review by a second agent. Subagents do not finish in this session.
- Not checked: the GEN8 counts against their records. The records are not on disk.

## Open

- `scripts/figure_geom.py` still cites `GEN8: 295/295 vs 36/295` in the docstring of `verify_envelope_orientation`. I left it to keep the change on `master` small. It is one of the two counts that cannot be checked.

## Pointers

- `~/.claude/skills` (repository of the two figure skills), commit `6e6d759`
- `~/.claude/skills/elfin-container-figure/references/campaigns.md`
- `docs/agents/eng/2026-12-12_0016_figure-audit-module.md`
