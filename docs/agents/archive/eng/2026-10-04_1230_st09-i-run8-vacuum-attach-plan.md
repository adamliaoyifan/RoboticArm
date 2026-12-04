# 2026-10-04 -- ST09-I run8 vacuum attach plan

- role: eng
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Run8 advanced G2 past detection authorization and stopped at
`VACUUM_ATTACH` with `CALIBRATION_REVISION_MISMATCH`. The next step should
first record both attachment-side scene revisions, then fix the single source
of the stale revision without weakening the attachment contract.

## Pointers

- `/tmp/elfin-st09-converge-i/docs/status/evidence/frame_migration/ST09-parallel-I-s5/m3/g2_single_box_run8_20261004/trials.jsonl`
- `/tmp/elfin-st09-converge-i/src/luggage_planning/luggage_planning/attachment_frame_contracts.py`
- `/tmp/elfin-st09-converge-i/src/luggage_planning/luggage_planning/attachment_frame_adapters.py`
- `/tmp/elfin-st09-converge-i/src/luggage_planning/luggage_planning/typed_driver_adapter.py`
- `/tmp/elfin-st09-converge-i/src/luggage_gazebo/scripts/m3_three_box_driver.py`

