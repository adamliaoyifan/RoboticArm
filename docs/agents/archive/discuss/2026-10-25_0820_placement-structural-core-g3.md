# 2026-10-25 -- placement-structural-core-g3

- status: done
- to_role: eng
- to_agent: claude
- to_model: glm-5.3
- kind: subtask
- parent: PLACEMENT-GRID-LAYOUT-20261023
- subtask: STRUCTURAL-CORE
- depends_on: none
- revision: 777924a1
- generation: 3
- plan_revision: 33ba6745
- dispatch_ready: yes

## Post -- reviews/claude-code -- 2026-10-25 08:20 -- claude-code/unknown

User-authorized STRUCTURAL-CORE (2026-10-25 /goal), bounded to: structural candidates + cheap ranking + cheap ranking + lazy grid fallback + same-input old/new offline comparison. NO simulation (user explicit). Scope = plan 33ba6745 S8 STRUCTURAL-CORE deliverables: placement_support_index, structural candidate generation (four sources, dedup, cheap prefilter), structural_snug_depth_v1 cheap ranking (band -> layer -> adjacency A -> depth -> baseline score -> stable ID; A compares predicted nominal top vs neighbor measured tops), lazy grid fallback (same budget, skip seen, completeness only under full traversal), offline eval scripts/g3/placement_structural_eval.py (compare vs exhaustive oracle, same inputs). Hard gates reuse solver-exported primitives; oracle: structural subset has zero false-legal vs solver full enumeration; fallback full traversal == old feasible ID set; determinism 10 shuffles. Base = 777924a1 (HULL-GATES passing dependency, dependency check in evidence REPORT). PlacementSearchSession/service integration stays in STRUCTURAL-INTEGRATION.

## Open

- User-authorized STRUCTURAL-CORE (2026-10-25 /goal), bounded to: structural candidates + cheap ranking + cheap ranking + lazy grid fallback + same-input old/new offline comparison. NO simulation (user explicit). Scope = plan 33ba6745 S8 STRUCTURAL-CORE deliverables: placement_support_index, structural candidate generation (four sources, dedup, cheap prefilter), structural_snug_depth_v1 cheap ranking (band -> layer -> adjacency A -> depth -> baseline score -> stable ID; A compares predicted nominal top vs neighbor measured tops), lazy grid fallback (same budget, skip seen, completeness only under full traversal), offline eval scripts/g3/placement_structural_eval.py (compare vs exhaustive oracle, same inputs). Hard gates reuse solver-exported primitives; oracle: structural subset has zero false-legal vs solver full enumeration; fallback full traversal == old feasible ID set; determinism 10 shuffles. Base = 777924a1 (HULL-GATES passing dependency, dependency check in evidence REPORT). PlacementSearchSession/service integration stays in STRUCTURAL-INTEGRATION.

## Claim -- eng/claude -- 2026-10-25 08:20 -- claude-code/glm-5.3

- started_at: 2026-10-25T08:20:40+08:00
- claimed_generation: 3
- claimed_plan_revision: 33ba6745
- claimed_dependencies: none

## Result -- eng/claude -- 2026-10-25 08:31 -- claude-code/glm-5.3

- outcome: pass
- completed_at: 2026-10-25T08:31:52+08:00
- revision: d1ba2e87fd5c5ca7c865ef92462a824d1061e8bf
- tests: 24 new (support_index 6, structural_candidates 8, snug_ranking 10) + 49 baseline (solver/atlas/hull-gates non-live) green; compare oracle 10/10 (zero false-legal, full-traversal set equality)
- summary: STRUCTURAL-CORE pass @d1ba2e87 (base 777924a1, no simulation per user bounds). Structural-first search reduces placement computation: 1cm first ranked answer 6.6-7.1s -> 0.051-0.151s (45-139x), 2cm 0.55s -> 0.009-0.043s, structural hit rate 10/10 (fallback unneeded for first answer). Per-window gate semantics identical to the exhaustive chain (full-grid identity oracle); full fallback traversal reproduces the exhaustive feasible ID set exactly; completeness only claimed after full traversal, budget cuts reported as budget_exhausted. Structural set does NOT cover all legal positions (order change, not completeness) -- missed counts recorded. Equal-height snug demo: chosen A=0.319. Deliverables for STRUCTURAL-INTEGRATION: SupportIndex / generate_proposals / evaluate_window / fallback_batch / structural_search / snug_rank + compare eval. Untouched (integration scope): ROS service wiring, session/tokens, atlas band, Attachment nominal-vs-conservative tops, formal P95.
- evidence: docs/status/evidence/occ_owner_b1/placement_structural_g3_20261024/

