# 2026-11-20 -- Retreat g3 engineering scope decision

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Verified38 manifest entries. Accept native single-object attribution and synthetic P2/P3 early-refusal mechanism; archived P4 is a positive certification control, not proof of a new initialized-map preparation run. P1/P5 remain not_evaluated. Sufficient evidence to define engineering priorities without further broad geometry review: capture repair, then bounded observation coverage qualification, then initialization change if usable measured corridors are demonstrated. Preserve g4 FAIL and all prior results. No product edits/live runs in this review.

## Acceptance

1. Capture repair: record execute terminal failure in stage/collector while preserving authorized recoverable pre-pick attempts; test healthy, held-payload failure, recoverable pre-pick, and capture completion/missing artifacts. Archive exact robot_description/semantic bytes, effective config/native identity and all request/response boundaries for future replay. Controller feedback plus stage monotonic intervals required for motion/wait decomposition.
2. Coverage qualification: use existing authorized views first; prioritize current measured-box placement/entry/release/retreat swept corridor and support evidence, not whole-container free percentage. Unknown remains blocked; observed occupied remains occupied. Prove a complete valid plan from the actual prepare entry on a coherent observed map. Scanning itself needs certified reachable poses and bounded time/action budget; do not use declared-free as permission to drive through unseen space. If existing views cannot cover the necessary corridor, report the precise missing volume and need for additional action; historical no-auto-extra-view constraint remains applicable.
3. Initialization: do not globally switch to unknown before positive coverage test. 'Empty of cargo' must not silently mean every in-hull voxel is physically free. Preserve sensor evidence and epoch identity; no epoch reset used as selective clearing. Unknown semantics cannot be weighted away by a coverage score. Exact online policy/observation budget must be frozen in implementation plan before dispatch. Too little evidence -> observation insufficiency, not capacity-full. Full route validation and map-change revalidation remain required.
4. Structural modeling waits for deployment geometry authority. Global retreat fallback is not compelled by this case; retain it as untested capability work.

Two numerical claims remain limited, without blocking the above mechanism decision:
- p1_mechanism_surface.py is a custom approximation, not the real bridge. It treats any free cell as a free column (contains `or True`);13 is not established as usable full-volume free columns. initialization_diff.json has7425 blocked columns and0 free columns under actual volume conversion. Do not merge the two denominators or infer placement feasibility from13.
- t2_camera_focus.py imports _seg_seg_distance but never uses it for mesh distance: it computes corner-to-triangle and triangle-vertex-to-OBB only, omitting edge-edge minima. 0.0295m is not a certified minimum/lower bound. Sampled SAT no-contact and native retained-scene acceptance are the scoped evidence; do not use2.95cm to set margins or claim physical safety. Full mesh-link sweeps and real observation provenance remain unavailable.

Do not launch another wide investigation or scored run merely to refine these unused scalar metrics. Engineering validation should use qualified existing consumers; add exact geometry controls only if the implementation will consume a distance. Model-string-aligned local requests are synthetic mechanism controls, not verbatim historical preparation replay. Repair readiness for usable packing remains conditional on observed coverage.

## Pointers

- docs/status/evidence/retreat_feasibility/20261120/claude_collect_g3/REPORT.md
- docs/status/evidence/retreat_feasibility/20261120/claude_collect_g3/t2_camera_focus.py
- docs/status/evidence/retreat_feasibility/20261120/claude_collect_g3/t5_p1_mechanism.py
- docs/status/evidence/retreat_feasibility/20261120/claude_collect_g3/initialization_diff.json
- docs/agents/discuss/2026-11-20_1304_retreat-decision-claude-g3.md
