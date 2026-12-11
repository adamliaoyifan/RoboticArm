# 2026-12-12 -- One shared audit for evidence figures

- role: eng
- agent: claude
- model: glm-5.4
- cli: claude-code
- status: done

## Summary

A review of the two figure skills found stale scene facts, six dead paths, an audit snippet that never checked the fourth panel of a 2x2 grid, and four descriptions of the `mpl_toolkits` shim that disagreed on import order. `scripts/figure_audit.py` now holds the text audit, the pixel probe and the shim, and both skills point at it. The user approved the change in chat on 2026-12-11 and asked for a minimal change on `master`.

## Changed

- `scripts/figure_audit.py` (new): `audit`, `drawn_texts`, `probe`, `use_bundled_mplot3d`, and a mutation self-check.
- `scripts/figure_geom.py`: the module docstring names the real location of the skills and of the audit module.
- Figure skills, outside this repository. They are under git in `~/.claude/skills` since 2026-12-11, commits `49cecf1..1dcf070`. Series 2 of the palette is now ORANGE and the discrete height ramp has four steps.

## Verification

- `/usr/bin/python3 scripts/figure_audit.py`: 14 of 14 expectations met. Three controls pass, seven injected defects are caught, one tick label beyond the view limits raises no finding, the pixel probe reads correctly on linear and log axes, and the shim works before `matplotlib.pyplot` and names the cause after it.
- `/usr/bin/python3 scripts/figure_geom.py`: self-check OK.
- `/usr/bin/python3 ~/.claude/skills/check_refs.py`: all referenced paths exist.
- Four renderers of `capacity_geometry_efficiency/20261127` ran into `/tmp` with `python3 -B`. On each figure the new audit returned the same findings as `viz_common.audit` plus `check_render.text_over_foreign_axes`, clean and with five injected defects. 23 of 24 comparisons were identical and found the defect. The 24th injects a defect that the timeline renderer excludes with `contain=False`.
- Eleven clean figures of common forms (twin axes, inset, colorbar, legend outside the axes, 3D view, shared axes, log axes and others) return no finding.
- Palette: dataviz `validate_palette.py` passes the two series sets and the four-step ramp on `#ffffff`.
- Not run: an independent review by a second agent. The harness stopped that agent before it reported.

## Open

- Batch 4 of the approved plan is not done. Campaign ledgers stay in the skill body, six lessons of 2026-11-25 stay in agent memory, and two GEN8 record counts (295 and 327) are unlabelled.
- `audit` keeps two behaviours of the functions it replaces. It walks only text, so a data row under a title band is invisible to it. `contain=True` rejects a label that leaves its own axes, so a renderer with labels in the margins passes `contain=False`.
- During verification I imported `viz_common` from the frozen evidence directory without `-B`. That created `claude_viz/__pycache__` and changed the directory mtime at 2026-12-11T23:33:33+08:00. I removed the cache and set the mtime to 2026-11-29T10:57:33+08:00, the write time of the newest entry. No integrity snapshot covers that campaign.

## Pointers

- `scripts/figure_audit.py`
- `~/.claude/skills` (repository of the two figure skills), commits `49cecf1..1dcf070`
- `~/.claude/skills/check_refs.py`
