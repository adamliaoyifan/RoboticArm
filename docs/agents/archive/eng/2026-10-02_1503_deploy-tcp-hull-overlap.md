# 2026-10-02 -- Deploy TCP contact inside the hull

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Drew the deploy-scene overlap between the collision-aware reachability atlas and the 7-face inner hull. ST09 treats those cells as suction-contact samples at one height, yaw bin, and payload, not as a box-center reachable volume. On the empty deploy atlas every reachable sample lies inside the hull: 340 yaw samples, 174 XYZ cells. The same hull has 1270 XYZ cells, so most of the interior has no reachable contact. The reachable contacts sit at the −X opening; deeper +X cells are unreachable.

## Pointers

- `docs/plans/frame_migration_st09_planner_convergence.md`
- `src/luggage_description/config/scene_tf_deploy.yaml`
- `src/luggage_planning/data/reachability_atlas_deploy/deploy_tcp_hull_overlap.html`
- `src/luggage_planning/data/reachability_atlas_deploy/deploy_tcp_hull_overlap_slices.png`
