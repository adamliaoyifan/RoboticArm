# 2026-10-17 -- Grasp offset propagation explanation

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Clarified the requested design only; no product code or runtime changes. Use a directed box frame B and suction TCP T, with G=T_B_T. Screen complete rigid tool and payload at fixed desired box pose in a private snapshot, search only admissible measured suction candidates, then verify whole-arm IK and approach/release/retreat paths. Propagate G unchanged through T_W_T_pick=T_W_B_pick G and T_W_T_place=T_W_C T_C_B_goal G. At attachment, bind the authoritative measured G and revalidate. Offsets rotate with box orientation; world-axis translation is not reusable across differently oriented pick/place poses. Background nominal geometry yields hypotheses only. Fixed-pose payload/world collision cannot be cured by changing grasp offset alone. No feasibility or performance result claimed.

## Pointers

- `docs/architecture/frame_contracts.md`
- `docs/architecture/eef_sensor_frames.md`
- `/tmp/elfin-placement-prior-g1/docs/architecture/placement_prior.md`
- `/tmp/elfin-placement-prior-g1/src/luggage_planning/luggage_planning/placement_prior_pick.py`
