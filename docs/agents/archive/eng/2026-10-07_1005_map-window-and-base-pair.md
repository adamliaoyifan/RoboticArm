# 2026-10-07 -- Map window and base-pedestal pair

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

The second-box map was already 38.7 s old when select started. The 69.4 s age is that gap plus return, pick, and the search up to field slot 57. This run's route budget was 120 s; the five recorded reasons other than lattice-no-chain and edge-build account for the extra 12.4 s inside the 121.9 s of row time. A stale snapshot now refuses before search, an admitted snapshot stays frozen for the route budget, and a repeated stale result ends the select. The base mesh sits 119 mm into the pedestal; the live scene now carries the one certifier pair `elfin_base` / `robot_pedestal`. Submission capture is installed. The full second-box gate and n=3 were not run.

## Pointers

- `/tmp/elfin-st09-converge-i/docs/architecture/motion_generation_convergence.md`
- `/tmp/elfin-st09-converge-i/src/luggage_planning/luggage_planning/route_producer.py`
- `/tmp/elfin-st09-converge-i/tests/st09_parallel/I/test_portal_submission_capture.py`
- `/tmp/elfin-st09-converge-i/docs/status/evidence/frame_migration/ST09-parallel-I-s5/m3/g3_twobox_rehearsal_20261007b/launch.log`
