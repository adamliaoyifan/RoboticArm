# 2026-11-20 -- G5 diagnosis scope decision

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Accept the scoped g5 startup-sequence diagnosis: actual startup performed only the pickup observation, integration receipts carried zero free/hit/changed keys, and observed-only qualification never obtained a valid map. Existing integration counters indicate processed observations, not useful in-domain evidence. Product original3 remains not_evaluated. No implementation change or live launch in this review.

## Decision

Next implementation should explicitly distinguish pickup perception from ULD observation and select a bounded ULD-facing sequence using existing configured views first. portal_observe_sim already exists in robot_poses.sim_deploy_update.yaml; its existence is not collision/path qualification, line-of-sight proof or authorization to execute a new startup action. Freeze view inputs and prove the path with current collision/unknown constraints before executing. One in-domain ray is necessary evidence of a functioning view, but is not sufficient coverage for a complete pick/carry/place/release/retreat plan. Require actual prepare success on the coherent observed map as the usability gate.

Capture prerequisites must be repaired before that live run: establish ten simulated seconds of recorded topic prehistory before product qualification, preserve earlier startup faults separately, and require five simulated seconds of actual post-failure topic data within a bounded wall budget. Historical average RTF does not guarantee future coverage or topic continuity. Keep the archived short-window verdict unchanged. Pre-execution contact evidence may be not_evaluated only with affirmative no-execution proof; recorder liveness, pose coverage, hashes and other applicable obligations still require audit. Merely observing zero completed boxes is insufficient because an attempted carry can fail with zero completions.

Scope two diagnostic claims: point_domain2 reconstructs endpoint containment for one middle frame, not ray/ULD intersection across every frame. All-window native free/hit counters provide the stronger in-domain-update evidence. Fusion time alone is not evidence of where rejection happened; source collects rays before the fusion stage. This does not change the startup-sequence conclusion. Do not broaden the report's finite pipeline controls into a universal pipeline-health or reliability claim.

Do not weaken VALID/unknown semantics, return to globally declared-free, add a fixed hull inset, or consume simulation geometry online to bypass the observed-only failure. Deployment-authoritative structural geometry remains an independent unresolved branch. Obtaining a valid observed map or one complete plan does not itself close g4 structural consistency or establish packing capacity.

## Pointers

- docs/status/evidence/g5_capture_repair/20261120/claude_diag/REPORT.md
- docs/status/evidence/g5_capture_repair/20261120/claude_diag/d1_point_domain2.py
- docs/status/evidence/g5_capture_repair/20261120/claude_diag/d1_free_hit.json
- src/luggage_gazebo/scripts/joint_operation_sim_driver.py
- src/luggage_gazebo/luggage_gazebo/operation_initialization.py
- src/luggage_description/config/robot_poses.sim_deploy_update.yaml
- scripts/production/reference_capture_audit.py
