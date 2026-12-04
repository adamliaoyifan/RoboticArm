# 2026-11-04 -- Next work after reset integration closeout

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Next work follows the existing dual-backend comparison and common-integration direction. The reset-contract rule-precedence opening is closed by the 21:29 review; do not reopen its completed campaign merely to start comparison. The old comparison contract needs a higher-generation version/capability/profile binding before execution. This is a status and sequencing review, not a runnable dispatch or merge authorization.

## Current state

- OctoMap run03 candidate cbdd5364, binary 21a86b34, has reported O9/V/P-H/L/R passes with the recorded bounded review. HEAD 9cc59da1 includes a subsequent driver fix; distinguish the scored candidate from that later tool repair. Automatic driver completion was not demonstrated by run03; manual R continuation remains explicit.
- Self-developed backend product a4ac889e, tool/head 18fa18ce: its structure acceptance is closed. The worktree is clean. That acceptance is not a cross-backend performance result.
- Primary HEAD remains c9506893; cbdd5364 is not its ancestor. The primary workspace contains unrelated staged and unstaged modifications. Prepare comparison and any later integration in isolated trees rather than modifying that shared state.
- The old approved comparison plan still binds grid 6f759022 and OctoMap 4c8f1862. Its 1cm workload and absent OctoMap placement interface assumptions cannot be carried forward silently to the newer 2cm/free-space/reset implementation. No current updated comparison freeze was found among the targeted plan and review pointers.

## Next sequence

1. **Bind the delivery and update the comparison plan.** Record separate product/tool commits, binary/install hashes and authoritative verdict pointers for both sides. Carry the gen4 reporting corrections, including measured GC reproduction versus inference about the historical run02 event. Supersede the old comparison plan with actual shared capabilities, agreed common resolution/input matrix, two comparison profiles, exact owner/model, commands, budgets and inherited acceptance mapping. Do not infer that the old 1cm gates passed at 2cm or force a new 1cm campaign as an unstated prerequisite.
2. **Check consumer compatibility and rehearse the real business path.** Inventory actual consumers and map surface/ROI/known-free, axes/units, unknown/free/occupied, snapshot identity/freshness, reset and failure semantics. Verify actual ComputePlacement callbacks and planning admission consume the selected fresh map; fresh post-transition robot inputs and rejection of old results remain mandatory. Distinguish the already-covered callback tests from complete multi-consumer integration. Repair a demonstrated gap through its own candidate/freeze rules.
3. **Run a common-input comparison in isolated installs.** Reuse the existing comparison framework after rebinding it. Freeze the same point clouds, timestamps, origins, TF, geometry and history. Report common full-ray and current-deployment profiles separately; compare only matching operations and work. Report input-to-readable-map, complete query and placement end-to-end timings, CPU/memory, correctness and missing capabilities. Do not use standalone surface_columns A/B or the reset campaign as a backend speed comparison. No new blanket two-hour reset rerun is required absent an impacted contract gate or demonstrated defect.
4. **Prepare common integration after the evidence and compatibility decision.** Create a separate integration branch, reconcile adapters/configuration, run the affected whole-chain regression and deliver a reviewable merge candidate. Product changes require applicable new qualification. Keep physical robot/Gazebo execution and production migration separate from the existing no-motion scope. The old plan explicitly withholds automatic production migration authority.

## Execution boundary

For the immediate next action, prepare the superseding comparison contract and consumer capability matrix; do not launch the obsolete plan unchanged. Exact commands, sample thresholds, workload/profile, evidence requirements, owner/model and dispatch_ready must be bound before dispatch. Existing frozen gates are reused or superseded explicitly, not supplemented by an open-ended wish list. No tests, live runs, merge or new agent dispatch were performed in this review.

## Pointers

- docs/agents/reviews/2026-11-04_2129_octomap-gen4-rule-adjudication.md
- docs/agents/reviews/2026-11-04_2046_occ-dual-backend-progress.md
- docs/agents/reviews/2026-11-02_2001_occ-structure-final-acceptance.md
- docs/plans/OCC_END_TO_END_BACKEND_EVALUATION_20261030.md
- docs/plans/OCC_SURFACE_FREESPACE_FINAL_DELIVERY_20261101.md
- docs/plans/OCTOMAP_RESET_VALIDITY_NEXT_20261103.md
