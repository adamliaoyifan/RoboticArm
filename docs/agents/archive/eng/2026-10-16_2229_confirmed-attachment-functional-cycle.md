# 2026-10-16 -- Confirmed attachment full functional cycle

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

At clean revision 501dea56, one exclusive unscored sim completed measured prior selection (C044_050, slot c017_003_f0_h0), pick, all 8 certified place legs, release, retreat, HOME and measured OCC confirmation. Diagnostic XY error 0.710 mm, Z error -0.874 mm. Exact attachment pose and stamp are preserved into Select. Replaying the captured vacuum request/response, measured prior response and Select context through production hardware plan_attached_box + TypedDriverAdapter (transport intercepted) yields a field-identical Select request, zero differences. This is captured-input consumer proof, not live F2 acceptance.

Release pose query succeeded and its raw output is preserved. Prior DYNAMIC_BODY/no-release-pose failure did not recur; root cause remains unknown and cannot be called fixed. Original legacy rehearsal exit 1 remains unchanged; separate explicit unscored functional report passes. Owned simulation stopped, domain 7 residuals empty. No performance claim and no formal F3 campaign. No product change this turn. Initial comparison script used numpy field truth evaluation and failed after generating the request; corrected reproducible comparison script uses ROS message dictionaries and passes.

Next: preserve this exact functional input bundle for repeatability; finish F2 actual hardware graph/caller case matrix and freeze both required F3 scenarios before scoring. Full native F1 and paired performance evaluation remain required.

## Pointers

- `docs/status/evidence/placement_prior/g1/release_probe_cycle01/prior-functional.json`
- `docs/status/evidence/placement_prior/g1/release_probe_cycle01/hardware-consumer-replay.json`
- `docs/status/evidence/placement_prior/g1/release_probe_cycle01/replay_consumer.py`
- `docs/status/evidence/placement_prior/g1/release_probe_cycle01/diagnosis.json`
- `docs/status/evidence/placement_prior/g1/release_probe_cycle01/cycle/trials.jsonl`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
