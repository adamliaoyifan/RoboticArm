# 2026-10-16 -- Owner-side full-depth OCC integration

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Checkpoint 5b2869cb adds conservative full-depth ray integration to the mapper and a distinct /cargo_map/integrate_container_depth_view endpoint using the existing IntegrateCargoView contract. Independent raw-depth versus semantic buffers prevent equal-stamp overwrites; shared used-stamp ledger prevents double counting. Existing readiness, settled, hash/revision and TF checks retained. Static-wall rays do not become cargo occupancy; one-voxel-diagonal terminal band stays unobserved, obstacle hits occlude their rear, closed-face entry is rejected, near-door obstacles remain occupied, unknown surface columns stay unknown until fully observed. Prior never mutates the map.

58 combined core/cargo/live ROS tests passed; added near-door case and final 11 core tests pass; package builds. Real ROS test with synthetic points proves independent buffers, unsettled refusal, measured acquisition provenance, and duplicate refusal across endpoints. This is not real sensor bootstrap, F2/F3 or speed evidence. No simulation/motion run this turn. Final process check observed an external pack-driver sim (launch PID 1568072); it was not started by this task and was left untouched. Queue behind it before any next simulation. Next wire settled camera depth into this owner interface, measure actual free coverage, then prior adoption and full offset grasp/place. CORE remains incomplete.

## Pointers

- docs/status/evidence/placement_prior/g1/depth_owner01/manifest.json
- docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md
