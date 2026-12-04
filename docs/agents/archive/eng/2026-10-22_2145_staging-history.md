# 2026-10-22 -- Staging purpose and history

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Traced current staging geometry to751129fd,2026-10-03: an exterior high
centerline anchor to help platform-to-opening planning and reduce corner
grazes. About19days old. Distinguished hard staging gate authored a71df14a
on10-16 in a separate branch, absent from scored7377959a, merged into G3
via8af46ad4 on10-19 20:08 after r5 success. Current architecture explicitly
requires staging hop rather than silently dropping it on endpoint failure.
No code edits or live runs; clarification only.

## Pointers

- `docs/status/evidence/occ_owner_b1/attachment_geometry_g4_20261022/visualization/staging_history.md`
- `/tmp/elfin-master-pack-baseline-g3/docs/architecture/placement_prior.md:570`
- `docs/agents/discuss/2026-10-22_2028_attachment-geometry-g4.md`
