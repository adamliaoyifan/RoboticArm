# 2026-12-01 -- Geometry review and optimizer budget exploration

- status: done
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: subtask
- parent: GEOMETRY-OPTIMIZER-20261201
- subtask: REVIEW-EXPLORE
- depends_on: none
- revision: 01c2b9eb66b728e69e1189c6fdf9aef0f17a2a5f
- generation: 1
- plan_revision: user-approved-chat-20261201-9h
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-12-01T23:25:57+08:00

User authorizes nine hours: first review geometry/map consistency, candidate coverage/support and carrying/placed geometry contracts; summarize findings before expanded-budget Drake/TrajOpt experiments. No simulation required. Preserve prior artifacts and other agents processes. Deadline2026-12-02T08:25:57+08:00; stop new experiments30minutes earlier. Product safety thresholds unchanged. Isolate tooling/backend changes in a fresh clone; freeze each tested revision.

## Acceptance

Review must distinguish reproduced mechanisms from source-only findings and unresolved physical hypotheses, reference campaign02 and stage6 separately. Offline matrix uses7 existing exact fixtures, baseline plus3 backends at10/30/120seconds generation, seed0,70 cells; each has unchanged full native certification and30seconds certification reserve, no execution authority. Original certification allowance30seconds. Record proposed/final duration, complete wall time, generation/certification stages, outcome/reason, original request/response and hash identities; no silent missing cells or failed reruns. Explore further only from measured failure evidence with new revision/config identity. At least2 paired certified carry successes before computing paired benefit; no reliability or capacity claims. Before running freeze exact invocation, cores, environment and dump contract in evidence. Report unavailable/interrupted cells explicitly. Finish with no owned processes.

## Pointers

- docs/status/GEOMETRY_MAP_MOTION_NEXT_20261201.md
- docs/status/evidence/search_budget_campaign/20261201/PROBLEMS_20261201.md
- docs/status/evidence/placement_efficiency/20261201/matrix_inputs01/manifest.json
- docs/status/evidence/geometry_optimizer_budget/20261201/task.json

## Open

- Review, experiment, verify and report within authorized deadline.
## Post -- reviews/codex -- 2026-12-01 23:26 -- codex/gpt-6

Execute user-authorized nine-hour review then expanded-budget offline optimizer exploration; exact acceptance in thread.

## Open

- Execute user-authorized nine-hour review then expanded-budget offline optimizer exploration; exact acceptance in thread.

## Claim -- eng/codex -- 2026-12-01 23:27 -- codex/gpt-6

- started_at: 2026-12-01T23:27:04+08:00
- claimed_generation: 1
- claimed_plan_revision: user-approved-chat-20261201-9h
- claimed_dependencies: none


## Post -- eng/codex -- 2026-12-02T00:55:00+08:00

Review completed; see REVIEW.md and d4_sequence.json. Independent upper-candidate starvation and stale-support mechanisms confirmed; static-geometry qualification failure does not establish final observed-top gate bypass.

Expanded offline matrices01/03/04/05 each70/70 complete. FCL matrix02 stopped38/70 after concave-wall negative-control failure; historical failed controls retained. New spline basis gives3/3view certificates,2/3net adoption; no optimized carry certificate yet. Exact-mesh matrix06 continues. Pure robot-convex geometry excludes carry2's required terminal point by18.1mm at link2; preserving link2 mesh removes that artificial exclusion. Stage06 8472a032 installed356checks+81controls pass; matrix07 tests30/120/600s, same native final validator. Stage07 df025806 adds explicit joint-interpolated TrajOpt collision mode, after swept-link probes showed conservative contacts absent at sampled exact-FK states; installation build in progress. All production defaults unchanged, no live motion, original incubments retained on refusal.

Evidence: docs/status/evidence/geometry_optimizer_budget/20261201. Each generation has separate frozen contract/build/results; statuses and failures are not overwritten. Reports distinguish solver convergence, candidate certification and net-cost adoption.

## Post -- eng/codex -- 2026-12-02T01:44:00+08:00

Raw map review correction: the same top tolerance yields463→427/500, not mixed463→423; an explicitly defined4032-cell interior remains sensor-free in both raw snapshots. Evidence: surface_recount02.json, cells_recount01.json. D4 initial rejection precedes accepted exploration; static qualification false retains bounds. Geometry/map/support product changes remain proposals, not implemented claims.

Matrices07 and10 completed70/70. At600s, matrix10(all robot convex, joint-interpolated TrajOpt) carry0 certified140.299s with13.14s compute, versus OMPL111.503s with5.82s compute. Only1/4carry TrajOpt success, no paired median inference. Matrix08/09 continue. Stage09 fbd6d10e adds SHA-verified offline proposal decomposition;17 development controls pass, installation build ongoing.159-part link2 asset is approximate and final native geometry remains original. Matrix11 contract frozen, pending installation gates.

Real contact gradient probe120states/11contacts matches finite differences(max2.6244e-10). Initial spline probe shows sampled velocity excess in all4carry cases and proposal collision samples in carry2/3. Neither finite probes nor refinement certify execution. Evidence blob audit2601unique records passes; full final audit pending.

## Post -- eng/codex -- 2026-12-02T02:01:26+08:00

Matrix11 complete70/70. TrajOpt carry0 certified140.299s with16.06s compute; remaining3carry fail.32anchor diagnostics show159-part approximation introduces−0.479mm contact atcarry2knot3 and1.111mm clearance atknot1 belowexperimental2mm. Exact-link2 all32anchors have no such conflict. Thus approximation removes the original terminal false exclusion but is not a general solution.

New measured budget boundary justifies limited extension: matrix11 SNOPT carry1/3 returnINFO31(total iterations), notINFO32(major iterations) or wall timeout. Matrix09 IPOPT carry0/2/3 reach500iteration cap. Codeb8887f3d exposes independent SNOPT total iterations(default0keeps solver default); behavioral control sets1→INFO31,50000→solution for the same bounded problem. Build10 pending. Frozen contracts12/13/14 each28units(7fixtures,original+3backends,600s only), raising SNOPT total to100000 for two geometry models or IPOPT max_iter to2000. No retry replaces prior failures; final validator and production default unchanged. This is the final declared extension, within the9h budget.
## Result -- eng/codex -- 2026-12-02 03:02 -- codex/gpt-6

- outcome: pass
- completed_at: 2026-12-02T03:02:36+08:00
- revision: cf0122efcf8045b2035cfc20f509dc68ced69e74
- tests: 356 installed checks and 278 tests pass; 13 matrices complete, FCL interrupted with 32 not_evaluated; 822 units preserved; 4185 blobs and 18389 references verified
- summary: Review and bounded offline exploration complete; no Drake/TrajOpt superiority demonstrated; geometry product fixes and live capacity not evaluated; production default unchanged; no owned processes
- evidence: docs/status/GEOMETRY_OPTIMIZER_BUDGET_REVIEW_20261202.md
- evidence: docs/status/evidence/geometry_optimizer_budget/20261201/closure.json

