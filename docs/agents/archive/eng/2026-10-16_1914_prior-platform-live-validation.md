# 2026-10-16 -- Platform repair measured; prior acceptance still incomplete

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous goal turn was progress (375ebf26 platform geometry fix). This continuation measured its effect: platform_geometry01 has support 0.86007435m and height 0.24717665m, versus support_capture01 height 0.44713799m; reduction 0.19996133m. Acquisition-only, no placement claim.

platform_multiview01 completed 9 measured container views, then detector crashed: duplicate _failure_message definitions shadowed the explicit-reason method. b333c9e6 consolidates the method; actual no-geometry/no-sealable-patch failure response and stale-age tests plus suction boundary test pass (4 tests); perception build passes.

platform_multiview02 demonstrates the repaired failure response (DETECT_TARGET_ASSOCIATION_AMBIGUOUS returned, later normal detection continued). Prior still rejects all 16 collision checks (NO_VALID_GRASP), measured box ~0.4958x0.3666x0.2472m. Camera contacts with private unknown/occupied voxels persist. Ordinary fallback proceeded into route search; no accepted prior offset or successful complete placement demonstrated.

Run invalidated by runtime interference: own launch became defunct while foreign master-pack obs_rel_06 launched and published pack_eval_driver registry. Old generic cleanup fallback then stopped foreign launch1651379, evidenced by stop.log; an attempted supervisor freeze did not prevent this. No further sim started. 87b9f4b0 starts rehearsal launch in a private session and uses explicit owned process-group teardown, with no global fallback. Real subprocess regression verifies foreign process and pidfile survive, including repeated cleanup after owned leader exit (1 pass). Final dedicated-domain process inspection empty. Raw requests, logs, contamination record retained.

F1-F3 and paired efficiency/performance remain incomplete. Next work: analyze exact new candidate contacts and measured coverage; obtain an admissible placement/grasp on a clean exclusive run, then complete full-chain gates. No safety/unknown-space thresholds changed.

## Pointers

- `docs/status/evidence/placement_prior/g1/platform_geometry01/height_comparison.json`
- `docs/status/evidence/placement_prior/g1/platform_multiview01/launch.log`
- `docs/status/evidence/placement_prior/g1/platform_multiview02/prior_summary.json`
- `docs/status/evidence/placement_prior/g1/platform_multiview02/interference.json`
- `docs/status/evidence/placement_prior/g1/platform_multiview02/stop.log`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
- `b333c9e6`
- `87b9f4b0`
