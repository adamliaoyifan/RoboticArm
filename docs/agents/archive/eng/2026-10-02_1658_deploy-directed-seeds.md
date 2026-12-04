# 2026-10-02 -- Deploy directed seed graph

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Wrote a directed seed graph beside each deploy reachability atlas. Nodes are the existing opening-connected joint seeds. Edges are 6-neighbor steps labeled inward, outward, lateral, or vertical. No Gazebo and no new sampling.

## Pointers

- `scripts/build_directed_seed_graph.py`
- `src/luggage_planning/data/reachability_atlas_deploy/directed_seed_graph.yaml`
- `src/luggage_planning/test/test_directed_seed_graph.py`
