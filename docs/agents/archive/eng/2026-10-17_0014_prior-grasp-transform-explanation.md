# 2026-10-17 -- Prior grasp transform explanation

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Clarified the read-only prior chain for the user; no product code or runtime was changed. With T_A_B mapping B into A, retain G=T_box_tcp across pick and place: T_world_tcp_pick=T_world_box_pick G and T_world_tcp_place=T_world_container T_container_box_place G. Screen paired placement/grasp candidates using complete rigid-tool geometry in a private snapshot. Candidate contact normals require the existing pick waypoint builder before deriving G. Bind the accepted measured candidate before pick; after attachment, use the admitted actual grasp and current joints for full-route certification. Template screening and endpoint clearance do not establish executable trajectories. This explanation does not complete functional or performance acceptance.

## Pointers

- `/tmp/elfin-placement-prior-g1/docs/architecture/placement_prior.md`
- `/tmp/elfin-placement-prior-g1/src/luggage_planning/luggage_planning/placement_prior_pick.py`
- `/tmp/elfin-placement-prior-g1/src/luggage_planning/luggage_planning/placement_prior.py`
- `docs/architecture/eef_sensor_frames.md`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
