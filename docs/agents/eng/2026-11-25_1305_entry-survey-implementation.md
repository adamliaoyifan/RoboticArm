# 2026-11-25 -- Once-per-empty-ULD entry survey

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open

## Summary

Implement the user-approved full-volume entry survey before loading. Preserve
unknown/occupied safety semantics and disable reactive ULD observation for this
policy. An independent archived provenance audit finds the112/192 overlapping
payload targets intersect only unknown cells; it does not establish a carry route.

## Verification

Source controls and existing startup regression:227 passed before the final
audit-compatibility additions. First collection failed due to ROS pytest plugin
autoload importing unrelated fixtures; retained, then scoped collection used
explicit test paths and disabled plugin autoload. Build/install and final focused
controls are pending; no live/product result is claimed.

## Pointers

- `docs/status/evidence/uld_entry_survey/20261125/PLAN.md`
- `docs/status/evidence/uld_entry_survey/20261125/provenance/REPORT.md`
- `docs/architecture/observation_priors.md`
- `src/luggage_gazebo/luggage_gazebo/entry_survey.py`
