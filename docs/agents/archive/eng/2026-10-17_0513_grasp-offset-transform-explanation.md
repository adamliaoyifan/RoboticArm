# 2026-10-17 -- Grasp offset propagation explanation

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Clarified the requested design without product changes or runtime execution. Keep the desired box pose fixed and search validated box-relative grasp transforms. Compose the same T_box_tcp with the measured pickup box pose and desired placement box pose. Check complete rigid tool geometry, carried payload, insertion and withdrawal in a private snapshot; final whole-arm planning remains necessary. Actual confirmed attachment replaces the proposed grasp for place planning. Template priors are conditional hints until measured geometry, suction patch, current state and snapshot identities are validated. Offset directions rotate with box orientation and must not be copied between world pick/place coordinates. This explanation does not claim new functional or performance acceptance.

## Pointers

- `docs/architecture/frame_contracts.md`
- `src/luggage_planning/luggage_planning/place_tcp.py`
- `/tmp/elfin-placement-prior-g1/docs/architecture/placement_prior.md`
