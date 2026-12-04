# 2026-11-16 -- Placement versus carried envelope audit

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Source audit: joint_operation.prepare_node._placements passes measured detection width/depth/height to enumerate_placements and placement_query; no attachment inflation in nominal placement admission. The subsequent rank_payload_clearance uses a proposed conservative geometry for clearance hints and retention, not full actual-grasp admission. Endpoint requests use actual frozen attachment conservative dimensions and pose. Installed production attachment policy contains size growth 10% each axis, yaw half-range 5deg and away-position error 5mm; envelope also encloses tilt, measured tool-box orientation and offset, so its tool-axis dimensions are not directly comparable axis-by-axis with nominal box WDH. No behavior changes.

## Pointers

- `src/luggage_planning/luggage_planning/joint_operation/prepare_node.py`
- `src/luggage_planning/luggage_planning/placement_prior/requests.py`
- `src/luggage_planning/luggage_planning/joint_operation/endpoints.py`
- `src/luggage_planning/luggage_planning/planning_contract/payload_envelope.py`
- `install-production/luggage_planning/share/luggage_planning/config/attachment_geometry.yaml`
