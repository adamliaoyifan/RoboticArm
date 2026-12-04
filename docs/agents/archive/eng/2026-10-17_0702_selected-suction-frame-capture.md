# 2026-10-17 -- Pin exact selected suction input frame

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous turn produced measured replay and demonstrated that first-four-frame capture missed both selected detection timestamps (progress). Commit a45be8a5 replaces detector-side immediate capture with an eight-frame owned input buffer. Each evaluated frame stores copied depth, region, transform and serialized top/model/result metadata keyed by instance, generation and integer nanosecond stamp. The actual _frame_to_detect success boundary pins only that exact key. Missing/evicted input is explicitly logged and never substituted; it cannot alter detection success. A lock protects staging/selection. Persistent limits remain four identities x four selected stamps, eight MiB per case; selection-event log is capped at64.

Tests verify exact offline replay, unselected input does not create case directories, oldest-frame eviction, wrong-generation refusal, copied-input independence, duplicate selection, byte/per-identity limits and exact nanosecond propagation through the real detector method. Thirty-two tests pass, one opt-in latency benchmark skipped. Perception build and diff check pass. No live run this turn; selected-frame capture still needs native validation before claiming the measured-center input gap closed. No safety/selection changes, no F1/F2/F3 or performance verdict. Goal active.

## Pointers

- `/tmp/elfin-placement-prior-g1/src/luggage_perception/luggage_perception/suction_input_capture.py`
- `/tmp/elfin-placement-prior-g1/src/luggage_perception/scripts/luggage_detector_node.py`
- `/tmp/elfin-placement-prior-g1/src/luggage_perception/test/test_detector_suction_boundary.py`
- `/tmp/elfin-placement-prior-g1/src/luggage_perception/test/test_suction_input_capture.py`
- `docs/status/evidence/placement_prior/g1/suction_selected_capture01/tests.log`
- `docs/status/evidence/placement_prior/g1/suction_selected_capture01/build.log`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
