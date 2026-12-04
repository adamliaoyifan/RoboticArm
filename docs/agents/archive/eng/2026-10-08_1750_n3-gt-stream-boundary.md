# 2026-10-08 -- One n=3 after the instance fix

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

The instance fix at `fb26620` was already committed. Before the run,
`check_install_matches_src.py` reported `checked=247 problems=0`
`dirty=1` (untracked figure script only). Startup checks passed
(clean room, semantic prewarm, layout rc 0, one `/clock`). One
deploy-scene n=3 ran and stopped on box 1 at release:
`VACUUM_DETACH` / `GT_STREAM_NO_PRE_SAMPLE`. The measured carry-on
was 0.495 x 0.361 x 0.247 m, `pca_source=measure`, and descend
completed. Vacuum-off was not sent. Map, p04, and handoff were not
reopened. After teardown, the empty GT record now keeps pose-block
count, seen model names, ign return code, and stderr. That source
change is uncommitted and not installed. No second n=3.

## Pointers

- `docs/status/evidence/two_box_confirm/2026-10-08_n3_post_instance_fix01/`
- `fb26620`
- `src/luggage_gazebo/scripts/m3_three_box_driver.py`
