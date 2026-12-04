# 2026-10-04 -- Scene sync without trimesh, instance_mask QoS

- role: eng
- agent: cursor-grok
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Static scene STL load no longer imports trimesh on the default path, and a permanent sync failure stops the auto-sync timer instead of warning every second. `/luggage/semantic/instance_mask` is published RELIABLE so the detector subscription can connect.

## Pointers

- `src/luggage_planning/luggage_planning/planning_scene_client.py`
- `src/luggage_planning/scripts/scene_manager_node.py`
- `src/luggage_perception/scripts/semantic_segmenter_node.py`
- `src/luggage_planning/test/test_vacuum.py`
