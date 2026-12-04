# 2026-10-15 -- Box height versus catalog depth

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Verified current source semantics: perception width/depth are the two top-plane
dimensions; height is top_z minus support_z, not the suitcase manufacturer's upright
height. For flat placement on a broad face this vertical height corresponds to the
physical thickness, commonly called catalog depth. Naming is ambiguous across these
domains, but the inspected perception-to-placement mappings do not interchange the
two dimensions. This inspection does not diagnose the reported factor-of-two error.

## Evidence

- top_support_estimator.py:447 computes height = top.top_z - support.support_z;
  :450 computes the midpoint center; returned width/depth come from the top estimate.
- luggage_detector_node.py:1549-1551 publishes box.width, box.depth, box.height
  without swapping these fields.
- pack_eval_driver.py:192 builds box_wdh as width, depth, height explicitly.
- placement_solver.py:558 unpacks box_size into box_l, box_w, box_h; :593 uses
  floor_container_z + box_h*0.5. Stacking similarly uses support peak plus half box_h.
- DetectedLuggage.msg declares fields width,height,depth, but declaration order is
  not tuple order; consumers must use named fields or explicit conversion.

For an upright catalog convention H=0.55,W=0.40,D=0.25 m, broad-face flat packing
uses footprint sides 0.55/0.40 and vertical height 0.25. Which footprint side is
called width depends on the local heading. Largest-face WH is a catalog convention,
not a universal requirement on meshes or ROS field names. Support is the actual
support surface (table or lower box), not always world ground z=0.

Recommended documentation/interface vocabulary: catalog_hwd versus footprint_xy
and vertical_extent, with explicit local-to-world rotation. Do not relabel or swap
measurements without inspecting the exact failing frame and asset transform chain.
No product edits or simulation were performed.

## Pointers

- `src/luggage_perception/luggage_perception/top_support_estimator.py`
- `src/luggage_perception/scripts/luggage_detector_node.py`
- `src/luggage_gazebo/scripts/pack_eval_driver.py`
- `src/luggage_packing/luggage_packing/placement_solver.py`
- `src/luggage_msgs/msg/DetectedLuggage.msg`
