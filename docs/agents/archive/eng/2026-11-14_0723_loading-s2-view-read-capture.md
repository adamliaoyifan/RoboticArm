# 2026-11-14 -- Named view read capture

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-VIEW-READ-CAPTURE
- base_revision: 2d25e2026c7dea23bbf3738af889470bab3fd974
- started_at: 2026-11-14T07:23:59+08:00
- completed_at: 2026-11-14T07:31:49.944790+08:00

## Summary

Actual20 association-failed views are consumed before retention;preserve their
exact evaluator inputs at successful named view read without authorizing a match.

## Requirement

No capture capacity,quality,association,perception,motion or packing changes.
Failed reads never select;optional capture failure cannot change view result.

## Changed

PickupViewService optional on_read;actual detector wiring/selection callback;
focused behavior tests,closest architecture and production README.

## Verification

Pre-edit baseline reproduces successful named read with present staged input
but0 selected cases;explicit exact pin control succeeds. Final source260/
installed260,0 failures/errors/skips;build51 stable/install checks241. Actual
constructed ambiguous association preserves exact input;real detector constructor
wiring exercised in isolated ROS175,existing173/174 RPC regressions included.

## Result

pass at 0d85ec8e9ecc772ab1cfb570f38028b3f3355dd4. No live rerun or matching-rule change.
Initial5 test failures were a raw CDR equality metric defect;disabled callback
case has all fields/evidence digest equal. Original failures remain durable.
Corrected test compares every logical wire field,source-bound view and raw depth
bytes;source02/installed01 pass. No product behavior changed for this correction.

## Pointers

- docs/plans/LOADING_S2_VIEW_READ_CAPTURE_20261114.md
- docs/agents/discuss/2026-11-14_0723_loading-s2-view-read-capture.md
- docs/status/evidence/loading_tolerance_go/20261114/view_read_capture/
