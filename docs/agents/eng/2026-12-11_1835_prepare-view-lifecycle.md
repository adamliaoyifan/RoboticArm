# 2026-12-11 -- Prepare and view lifecycle currentness

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- base_revision: 18e6ae511b66d55db59895d86c206d0294a9b690

## Summary

WP-1 implements the user's metadata-only lifecycle/world policy at the existing four prepare/view `planning_current` callbacks. O uses its lease lifecycle check; G now provides the symmetric qualified-summary lifecycle check. Fixed authority fields include verified-empty provenance; revision, observed revision and acquisition time must progress monotonically. Prepare/view enforce fresh age even when full captures use static persistence. No change to the native content comparison helper, frozen observation/static world checks, finalizer refresh paths, or mandatory fresh native execution checks.

## Requirement

Direct user instruction on 2026-12-11: stay on jerk5-observed-placement, no Gazebo, preserve OPEN.md and pre-existing untracked files, two independent commits. Because OPEN.md is explicitly frozen, this direct assignment does not create a mailbox row or invoke mailbox-mutating lifecycle helpers. User subsequently clarified: fix affected cases only, report baseline failures separately, do not modify unrelated files.

## Changed

Added shared strict lifecycle progression predicate, metadata-only O/G planning currentness and G lifecycle API. Updated the closest mapping/planning documentation. Behavioral tests use the real ports and prepare/view callbacks to demonstrate metadata-only admission after sensor content changes, strict age/authority rejection, immutable retained evidence and release cleanup.

## Verification

- Focused mapping plus the requested preparation/view/runtime/G suites: **594 passed**, zero failures, 5.71 s. Initial run's six failures lacked OBSERVER_CORE_CLI; corrected command and original log are retained.
- Broad planning/mapping suites: **3494 passed, 22 failed, 365 skipped**, plus 157 subtests. Initial environment attempts lacked scripts/production import path or ROS writable logging; corrected run retained separately.
- Isolated baseline imports from git archive of 18e6ae51 reproduce **20/20** selected non-ROS failures. Two ROS baseline controls are tracked separately in the final verification report. Unrelated tests remain unchanged per user clarification.
- Standard installed verification follows WP-2, then is recorded in the final delivery note. No live product qualification is claimed.

## Result

WP-1 affected-scope behavior is green. Full-suite existing failures and skipped live/native gates remain explicit; no global green claim.

## Pointers

- `docs/status/evidence/fused_branch_eval/20261211_occ_hysteresis_ablation/wp1_focused_final.xml`
- `docs/status/evidence/fused_branch_eval/20261211_occ_hysteresis_ablation/wp1_all_attempt3.xml`
- `docs/status/evidence/fused_branch_eval/20261211_occ_hysteresis_ablation/wp1_baseline_attempt2.log`
- `src/luggage_mapping/README.md`
- `src/luggage_planning/README.md`
