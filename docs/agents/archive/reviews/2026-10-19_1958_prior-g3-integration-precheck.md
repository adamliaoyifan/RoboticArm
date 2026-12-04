# 2026-10-19 -- Placement prior and G3 integration precheck

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

User requests integrating placement-prior-g1 before experiments. Read-only
precheck pins source f3209f3f and proposed target baseline ce361117. Merge
destination was asked asynchronously: recommended a separate integration
branch/worktree rather than altering master or the active G3 worktree.
No merge, source edit, build, simulation or scored trial performed yet.

## Findings

- Source branch is clean. G3 has an unrelated motion_planner_node.py edit
  and untracked pydeps-frozen; neither is an integration input.
- Master remains a920f4bd. The branches' common ancestor is b1de4cb9.
- Legacy git merge-tree dry analysis reports 25 conflict-marker blocks,
  including mapper, placement consumer, route producer, scene adapter,
  typed adapter, driver, launch and assets. This is semantic integration,
  not a fast-forward or a ranking-only cherry-pick.
- Prior source includes measured grasp offsets, private local IK witnesses,
  volume querying, physical attachment fixes, scene acknowledgement and
  cleanup fixes, capture tools and simulation changes.
- Latest CORE progress at 2026-10-19 09:39 records local joint-path and
  measured-request native checks; formal broader F1/F2/F3 and paired
  performance acceptance remains incomplete. Integration thread is open.

## Recommended Integration Boundary

- Preserve G3 OccupancyMapStore ownership, epoch/revision/digest and
  pending/confirmation semantics. Prior volume service must read the same
  owner and snapshot; no restored direct mapper mutation.
- Adopt prior grasp selection before pickup; actual measured attachment
  remains authoritative after pickup. Local witnesses are not full routes.
- Preserve complete-route certification, scene refusal/cleanup guards and
  current budgets; keep prior absence/staleness fallback explicit.
- Preserve the explicitly selected G3 kinematic validation profile rather
  than importing the prior branch's dynamic release behavior wholesale.
- Independently build generated message changes and all consumers; test
  cross-branch identity, scene, attachment, release and fallback contracts
  before a separately frozen experimental run.
- No speedup claim from diagnostic warm-cache timings; baseline and prior
  must use the same integrated runtime and report cold preparation cost.

## Pointers

- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-integration-g1.md`
- `/tmp/elfin-placement-prior-g1/docs/plans/placement_prior_g1.md`
- `f3209f3f`
- `ce361117`
