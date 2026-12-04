# 2026-10-17 -- Release contact reproduction

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous turn was progress: source audit corrected the release sampling boundary. Added opt-in bounded release capture at clean product commit `8e3d44e5f7d48136a50207264cb3e1c54e0f731d`: raw Gazebo pose/contact streams, host timestamp/byte-offset journal, driver vacuum/recreation/post-release-motion/settle events, release SDF, and termination manifest. Limits are 90 s and 8 MiB per raw stream per box. No planning inputs, collision masks, safety thresholds, physics, or shared OCC behavior changed. Fifteen recorder/entity tests pass; luggage_gazebo build passes. Recorder tests exercise byte limits, silent topics, reader failure, exact bytes, termination flushing and child reaping.

One frozen unscored two-box rotated rehearsal retained the original 3 samples/view and all input hashes. Exit 1 after 672.915 s; both boxes executed 8/8 motion segments. First HOME, XY 0.936 mm. Second PLACE_VERIFY_XY, XY 47.329 mm. All dedicated domain 7/8 processes were absent after owned teardown. No formal acceptance or performance claim.

New direct evidence: first box has old/new entity IDs 102/107 and first recorded container contact 0.104 s after the creation response. Second newly created entity 122 initially has XY (-1.979997994, 0.484990677), essentially matching the requested goal. At that same simulation stamp 484.223 its body_collision already contacts airport_container_real/container_link/collision_mesh. First contact message has 143 positions spanning world X [-2.244982,-2.222186], Y [0.618906,0.654398], Z [0.584154,0.797186]. The same entity reaches >5 mm XY displacement at stamp 485.590. This rules out a 47 mm initial spawn offset for this run and establishes immediate box/container contact followed by displacement; it does not establish every force or exclude concurrent mechanisms.

Limits: raw streams hit their byte caps. Second pose window is [483.855,485.830]; contacts cover [484.223,484.807], ending before the >5 mm threshold. No force/depth fields were published; audit uses null rather than treating parser defaults as measurements. No absence-of-contact or full-interval causal-replay claim. Existing full typed motion and final settled verification remain captured. Next action is offline comparison of physical box/container geometry with the certified payload/scene at this exact release target, before any further live repetition. In particular, explain why a certified route ends at a pose with immediate physical contact. Original F1/F2/F3 and paired performance gates remain incomplete.

## Pointers

- `/tmp/elfin-placement-prior-g1/src/luggage_gazebo/luggage_gazebo/release_capture.py`
- `docs/status/evidence/placement_prior/g1/release_capture_build01`
- `docs/status/evidence/placement_prior/g1/release_contact_fixture01/manifest.json`
- `docs/status/evidence/placement_prior/g1/release_contact_cycle01/result.json`
- `docs/status/evidence/placement_prior/g1/release_contact_audit01/analyze.py`
- `docs/status/evidence/placement_prior/g1/release_contact_audit01/result.json`
