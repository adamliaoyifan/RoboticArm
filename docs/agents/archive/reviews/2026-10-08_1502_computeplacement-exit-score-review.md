# 2026-10-08 -- ComputePlacement exit-score plan review

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Request changes before implementation. Read targeted production files in satellite worktree HEAD 33eb1ef and compared the primary solver. No code or simulation changed. The plan does not identify which divergent implementation it targets: primary solve_placement uses max(score), satellite uses the frozen layered sort key, and RouteProducer records placement score without using it as its primary order. The proposed score may change a legacy preferred point without affecting production online selection.

## Findings

1. Blocking baseline/wiring ambiguity: satellite placement_solver.py:1017 selects min(_candidate_sort_key); its key at 461 puts support layer and depth before score. ranked_feasible_candidates at 1143 has another ordering; route_producer.py:1058 states placement score is recorded only. Primary solver:448 still uses max(score). Bind exact worktree/revision/profile, trace returned candidate order and selected route, and add an end-to-end behavioural ordering test. A claim that the penalty lets an upper layer beat a lower one is false under the satellite's lexicographic layer-first key.

2. High semantic mismatch: the proposed swept hanging box represents a prospective same-size box's ingress/egress proxy, not the current empty tool's post-release retreat. Future candidate F may overlap C, lose support, or already have a blocked lane before C is added. Counting all current feasible F confounds lost capacity, existing obstruction and newly blocked access. Define a future-access heuristic explicitly; exclude mutually incompatible future placements and count only incremental blockage of baseline-available proxy lanes. No proxy result certifies a complete route.

3. High geometry contract gap: the single diagonal endpoint-union AABB is conservative for fixed-orientation straight translation, but can penalize empty corners that no box visits and differs from the actual multi-hop corridor. Specify box/TCP/contact transform, yaw, frame origins, floor offset and limit semantics, especially 1.55 m in container_link versus floor-relative z. Do not introduce a packing-to-planning import cycle for retreat_height. Prefer explicit shared geometry inputs and an accurately named proxy. Add diagonal-AABB false-positive and rotated-box tests.

4. Medium sampling bias and complexity: denominator varies by C, current box type, atlas coverage and top_n, while equivalent windows and yaw variants can duplicate a physical lane. A deeper candidate with no eligible future points gets zero regardless of usefulness. Deduplicate lane families or document sampling weighting; report denominator absence as unknown/not_applicable, not proven nonblocking. Include top_n sensitivity and worst-case 2000-candidate runtime (about four million ordered comparisons), charged to request time even without ROS.

5. Medium unsupported weight dominance claims: 0.12 < 0.15 only protects a full confidence difference of 1, not arbitrary observed versus unobserved support. Support/clearance terms can overturn the simplified layer comparison. On satellite, lexicographic fields dominate all these numbers anyway. Treat min/max and 2.5 as a tunable heuristic policy, not a non-overfitted theorem; test full-score combinations. Do not reintroduce broad atlas-unknown rejection under a soft penalty.

6. Medium insufficient acceptance: existing tests largely assert a constructed preference. Require deployed-path propagation, unchanged feasibility/reasons, frame and opening-side invariance, same-row and mutual exclusion, duplicate/top_n effects, stacked-support cases, current-obstacle baseline and computation cost. Start shadow-only on saved complete requests; do not claim n=3 benefit or tune to the previous 1.266/1.232 pair. Current live blocker remains grasp-instance ambiguity, not proven need for this score.

## Recommended Scope

First bind the target baseline and decide which production selection policy is intentionally changed. Then add a shadow-only future-access proxy with no selection effect and evaluate known saved layouts. Decide whether score/order integration is justified from that evidence. Retain all hard safety gates and exact route certification; no simulation needed for this planning review.

## Pointers

- `src/luggage_packing/luggage_packing/placement_solver.py` (primary max-score implementation)
- `/tmp/elfin-st09-converge-i/src/luggage_packing/luggage_packing/placement_solver.py`
- `/tmp/elfin-st09-converge-i/src/luggage_planning/luggage_planning/route_producer.py`
- `/tmp/elfin-st09-converge-i/src/luggage_planning/luggage_planning/reachability_wavefront.py`
- `docs/architecture/placement.md`
- `docs/agents/discuss/2026-10-04_1710_st09-i-g3-fix-g2.md`
