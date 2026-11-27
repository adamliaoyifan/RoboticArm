# Independent O3 and evidence-hook review

- Reviewer: Codex `/root/prefilter_impl`; 2026-11-27.
- Reviewed base: `5e34d3c3cc1180d063fe5c9959c7955acf3fdf0f` plus root-owned dirty changes.
- Exact inspected file hashes and tracked diff: `review_manifest.json`, `review_product_diff.patch`.
- Scope: `certified_layout.py`, `placement_frontier.py`, `planner.py`, `preparation.py`, `runtime_ports.py`, and new `released_geometry_evidence.py`.
- Reviewer changed no product files. No Gazebo, native RPC, or nine-decision archive replay was run.

## Finding R1 — expired prefilter result still spends a native opportunity

Severity: medium; search coverage/accounting, without a safety bypass.

**Status: closed after independent verification at
`a100f0936105ba2ebc5ceb100f27537d7ced1dfb`.** The following original
description and failure artifacts are retained to explain the defect.

In `preparation.py` the check after `candidate_prefilter` calls `stopped()`,
which covers cancellation and the whole-operation deadline. It does not cover
the candidate, improvement, or planning deadline passed to the prefilter.
A non-rejecting prefilter that returns after its candidate slice is therefore
followed by slot/native charging, Atlas augmentation and `candidate_scheduled`.
The planner then reports `CANDIDATE_SLICE_EXPIRED` and never calls the endpoint.

`review_deadline_probe.py` exercises the real preparation and planner with the
existing `coverage_case` fixture, deterministic fake clocks and stub endpoints.
It changes only the first prefilter completion time, to its supplied deadline
plus 1 ms. The control consumes six native credits and makes six endpoint calls;
the late case consumes six credits and makes five calls. The expired first
candidate also appears in the Atlas calls. Full candidate names, deadlines,
quota counters and refusal are in `review_deadline_probe.json`.

Before charging credits or invoking Atlas, check the minimum of the current
candidate, improvement and planning deadlines. Preserve phase handoff by
continuing on an expired candidate slice; cancellation/whole-operation expiry
can retain their existing terminal path. Add a behavior regression asserting
that the expired candidate neither reaches Atlas/native nor consumes credits,
and that later regions retain the opportunity. This finding is open at the
captured product revision. The subsequent owner fix was verified below.

### R1 closure verification

Root added the missing minimum-deadline check before both credit charging and
Atlas, with a `time_deferred` branch record and continuation to other scheduled
regions. Cancellation and whole-request expiry retain the earlier return.

The reviewer reran **the unchanged original probe**, writing new output to
`review_deadline_fixed.json`. Both control and delayed-prefilter cases now
consume six native credits and make six actual endpoint calls. The first
expired candidate is absent from Atlas calls, and no expired candidate reaches
the planner. The delayed run visits one additional valid pose (four slot
credits versus three in the control), while preserving all six endpoint
opportunities. The original `review_deadline_probe.json` remains unchanged.

Independent focused verification of `test_preparation_geometry_prefilter.py`
and `test_search_coverage.py` passes **8 tests** in 0.69 seconds, including
candidate-slice expiry, whole-request expiry and cancellation controls.
`review_deadline_fix_tests.log` retains output;
`review_deadline_fix_manifest.json` binds the product revision, product/test
hashes, unchanged probe, and both before/after artifacts. No product files were
edited by the reviewer.

## Other reviewed behavior

- Selection stores every certified contender and recomputes bands from the
  complete set. Floor/support height and the deepest certified region plus its
  next shallower neighbor are applied before area preferences. A shallower
  winner does not move the anchor. No arrival-order defect was found; all 24
  permutations of the focused four-contender case select the same winner.
- Hull-boundary preference precedes area. Connected and disconnected openings
  remain separate. The band is request-wide and uses measured dimensions and
  the pinned map resolution. It is documented as a ranking preference, not a
  safety margin or an uncertainty estimate.
- Repeated certificates have separate indices and complete score/selection
  events. Equal scores including candidate ID retain the first certificate,
  with `stable_equal_score` for the other. A candidate ID is consequently not a
  unique certificate key. This is explicit and covered by the focused test.
- Proven geometry refusals precede both credit charging and Atlas, and receive
  their own branch status and trace. The rejection coverage test confirms nine
  such refusals leave six endpoint opportunities. The R1 expiry case is the
  remaining distinction between preparation opportunities and actual calls.
- Cancellation/whole-operation expiry is checked after a non-rejecting
  prefilter; native solve retains its own checks. No new motion or native work
  bypass was found. This review does not claim hard real-time preemption of CPU
  work or of the new evidence serialization.
- Runtime takes the baseline after COMPLETE, robot-settled observation and
  `finalize_world`. The new recorder receives snapshots and a record callback,
  with no scene/map mutation capability. It explicitly writes
  `static_geometry_qualified=false` and `retain_existing_bound`, including when
  temporal qualification succeeds. Tests compare serialized own and neighboring
  static objects byte-for-byte for both temporal outcomes. Top observation
  remains the existing adoption criterion; the temporal evidence does not
  establish a complete measured object or replace 10% / 5-degree uncertainty.

## Verification and limits

`review_pytest.log`: **34 passed**, 1.14 seconds. Tests:

```
src/luggage_planning/test/test_certified_layout_resolution.py
src/luggage_planning/test/test_adjacent_layout.py
src/luggage_planning/test/test_preparation_geometry_prefilter.py
src/luggage_planning/test/test_operation_runtime_maps.py
src/luggage_planning/test/test_search_coverage.py
```

Environment: ROS Humble; frozen
`/tmp/elfin-compact-capacity-20261126/install-production/local_setup.bash`;
source roots `luggage_mapping`, `luggage_description`, `luggage_planning`,
`luggage_packing`, `luggage_perception`, and planning/perception test directories
on `PYTHONPATH`; `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`. An initial probe import
attempt omitted the perception test directory and failed with missing
`pickup_continuation_fixtures`; no behavioral case ran in that attempt. Adding
the repository test directory fixed environment setup without product edits.

This is a bounded code/behavior review, not capacity validation, a live success
rate claim, or approval of static geometry shrinkage. The separate archive
replay remains owned by the cleanup agent.
