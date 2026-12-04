# 2026-11-18 -- GEN4 read-only O/RGB-D acceptance

- role: test
- agent: claude
- model: glm-5.3
- cli: claude-code
- status: open

## Summary

Claimed Q-20261118-7 (supersede stop-ack on GEN3 first) and executed
docs/plans/POST_REFACTOR_ACCEPTANCE_G4_20261118.md at HEAD c4b72876
(base 9e8781fa + 9 recorded docs-only paths), strictly read-only.

Outcome: CP0-CP5 all pass. **CP6 fail/incomplete**: driver THREE_BOX_PASS with
3/3 boxes complete (attachment repair held — GEN3's box2 RIGID_PLUGIN_LOAD_
UNCONFIRMED did not recur; 3/3 single-injection carries + confirmed detaches),
but the runner exited 1 INCOMPLETE because box3's selected suction-input
acquisition snapshot was missing the color image in its 1s history ring
(capture loss; `SELECTED_ACQUISITION_INCOMPLETE` → `SELECTED_RAW_ACQUISITION_
MISSING` for the valid gen-6 top_domain). No retry — the driver stage had
begun, consuming the single scored budget. scoped_verdict=FAIL_INCOMPLETE;
whole_project=incomplete (hardware executor + 27 pending migrations as debt).

Evidence: docs/status/evidence/post_refactor_acceptance/20261118/attempt04/
(REPORT.md + summary/per_box/timing/issue_ledger + 8554-file
ARTIFACT_MANIFEST.sha256, 1.3GiB). Review thread:
docs/agents/discuss/2026-11-18_1903_post-refactor-acceptance-claude-g4.md.

Maintainer next: color-image ring gap root cause (needs publisher-side trace;
do not infer congestion), audit-authority rule for captured-but-unjoinable
case-002, then a fresh-world re-score generation.

## Pointers

- docs/agents/discuss/2026-11-18_1903_post-refactor-acceptance-claude-g4.md
- docs/status/evidence/post_refactor_acceptance/20261118/attempt04/REPORT.md

## Maintainer clarification -- 2026-11-19

The original GEN4 verdict above remains unchanged. Subsequent byte-bound audit
found RGB at -67ms in the preserved window; it was the exact-stamp join that
refused, not proof of a publisher/ring outage. The separately authorized nearest
15Hz policy closes that offline evidence issue without changing old verdicts.
See docs/status/evidence/rgb_capture_association/20261118/REPORT.md.
