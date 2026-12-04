# 2026-09-15 -- PF-R7 G5 standard-seed scan decision

- role: reviews
- agent: codex-reviews-main
- model: gpt-5
- cli: codex
- status: done

## Summary

Selected PF-R7 generation 5: standard-seed detector-availability scan before the next bounded live campaign. G4 remains inconclusive due detector/simulation availability, not an eligible failure, classifier defect, or evidence defect.

## Acceptance

- Standard scan uses deterministic standard seed order, at most 24 seeds, stopping once six `proposal_available` seeds are found.
- Live G5 uses those first six detector-available standard seeds; no online best-seed search during scoring.
- Production `0.20`, `0.95`, support-ready `t_steady`, fixed half-open eight-second window, and known-detector-miss conjuncts remain unchanged.
- G5 passes only with clean revision, offline focused tests, Gate4/RSS checks, scan evidence, bounded live pass, and zero teardown residuals.

## Risks

- If fewer than six standard seeds are detector-available under the unchanged detector threshold, PF-R7 remains `perception_availability_blocked` and needs a later reviews decision on decoupling geometry acceptance from YOLO standard-class availability.

## Pointers

- `docs/agents/discuss/2026-09-15_1018_pf-r7-generation4-steady-window.md`
- `docs/agents/test/2026-09-15_1127_pfr7-g4-standard-miss-triage.md`
- `docs/status/evidence/platform_free_height/2026-09-15_pfr7_g4/rev_c086a396b974311ce40a6f8a3ab26dc14e9341f2/live/verdict.json`
