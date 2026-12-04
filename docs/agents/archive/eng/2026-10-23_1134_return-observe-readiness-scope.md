# 2026-10-23 -- Return-observe readiness dependency scope

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Read-only source investigation; no code or simulation. Business dependency: placement_planner computes placement candidates; an unloaded named return-observe motion does not call it to generate its target. Current implementation deliberately uses whole registered-graph identity/readiness admission: driver typed plan_motion unconditionally requires_graph_ready; FrameRuntime builds one gate over all configured other peers; placement_planner is in the packing graph. Thus an expired placement peer revokes admission even for a named-pose motion. Runtime readiness latches revoked; later heartbeat alone does not heal it, per architecture.

This explains the observed post-verify failure; it is not evidence that return-observe needs a placement solution. Architecture currently specifies global revocation semantics, so action-scoped dependency admission would be a documented policy change rather than merely removing one check. A future design should distinguish cycle/placement readiness from unloaded named-motion dependencies, preserving relevant frame/scene/controller identity, collision/admission checks and explicit recovery. Both client and server runtime gates must be assessed; deleting the driver's check alone may still be rejected by server-side admit_request/authorize_effect. No implementation chosen or authorized by this diagnostic question.

## Pointers

- `/tmp/elfin-master-pack-baseline-g3/src/luggage_planning/luggage_planning/typed_driver_adapter.py:724`
- `/tmp/elfin-master-pack-baseline-g3/src/luggage_description/luggage_description/ros_frame_bindings/runtime.py:180`
- `/tmp/elfin-master-pack-baseline-g3/src/luggage_description/luggage_description/runtime_readiness.py:98`
- `/tmp/elfin-master-pack-baseline-g3/src/luggage_planning/scripts/motion_planner_node.py:659`
- `docs/architecture/frame_contracts.md:265`
- `docs/status/evidence/occ_owner_b1/release_xy_only_20261023/REPORT.md`
