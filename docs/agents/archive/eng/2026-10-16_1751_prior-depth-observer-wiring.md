# 2026-10-16 -- Settled camera depth to map owner wiring

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Checkpoint 594c4252. Added ContainerDepthObserver: exact positive image/intrinsic stamp, optical frame and dimensions; finite pinhole calibration, unsupported distortion refusal; existing six-joint motion stability gate driven by sensor times; exact cloud stamp; owner schema/stamp/revision echo checking. Preserves measured unknown ratio. Capture includes image, calibration, joint window, optical cloud and service boundaries. Driver opt-in bootstrap uses certified GoTo portal, 3 settled acquisitions and certified return before pickup; raw GoTo/stat calls now captured too. No prior scene/map mutation.

17 focused tests pass, actual ROS observer-to-owner test passes using explicitly synthetic image/joints/TF, 2 packages build. No actual camera bootstrap or full pickup/place acceptance. External baseline sim ended but six domain-7 bridge processes remained live at 17:49, reparented to PID 2062. Did not launch a second sim or stop foreign resources. Queued ownership/cleanup question Q-20261016-3 to the baseline owner via prescribed file mailbox. No simulation or physical motion this turn. Next recheck slot, execute non-scored --bootstrap-depth-map --acquire-inputs rehearsal with exact captures, measure actual known-map coverage and prior choices before full cycle. CORE and goal remain incomplete.

## Pointers

- docs/status/evidence/placement_prior/g1/depth_observer01/manifest.json
- docs/agents/discuss/2026-10-16_1751_prior-sim-slot-residuals.md
- docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md
