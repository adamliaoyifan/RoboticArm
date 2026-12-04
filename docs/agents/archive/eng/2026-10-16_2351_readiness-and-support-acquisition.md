# 2026-10-16 -- Readiness capture and measured support starvation evidence

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous goal turn advanced bounded observation and preserved a readiness failure. This turn ran readiness_capture01 at clean c68242d5: acquisition completed without lease expiry. Bag receiver recorded eight peers, continuous heartbeat sequences and maximum gap 0.481 s (existing lease 2 s). Initial MISSING_PEER transitioned to READY. This does not prove delivery to every peer or fix the previous intermittent failure. Original acquisition-only exit code retained.

Full five_frames_cycle02 then passed startup/observation but refused first pick with DETECT_FULL_GEOMETRY_REQUIRED. No prior call or pick occurred. Capture ring has 38 joined measure events versus four processed measure detection frames; all four report DETECT_SUPPORT_UNSTABLE. Twenty-one processed frames are hold_track and correctly cannot establish fresh support height. Five valid measured fits are required. Latest-only queue coalescing is a source-established mechanism and plausible starvation explanation, but exact replacement order is not captured, so no estimator or threshold change is justified yet.

Generic detect replay manifest says complete; inspection finds refs plus summaries but lacks exact failed cargo/raw support-fit arrays. Commit 72a74f24 adds opt-in bounded failed measured-fit capture: eight cases, 16 MiB arrays each, timestamps, result and history, preserving invalid status. No tracked frame is relabelled. Three capture behavioral tests and perception build pass. Next captured rehearsal plus queue analysis before another behavior change. Both stacks stopped, domain 7 verified empty. F0-F3 and performance remain incomplete; no reliability/speedup claim.

## Pointers

- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
- `docs/status/evidence/placement_prior/g1/readiness_capture01/heartbeat_summary.json`
- `docs/status/evidence/placement_prior/g1/five_frames_cycle02/diagnosis.json`
- `docs/status/evidence/placement_prior/g1/five_frames_cycle02/cycle/trials.jsonl`
- `src/luggage_perception/luggage_perception/support_geometry_capture.py` (isolated worktree)
- Isolated product commit `72a74f24`.
