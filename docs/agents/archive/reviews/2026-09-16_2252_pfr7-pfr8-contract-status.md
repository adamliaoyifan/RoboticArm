# 2026-09-16 -- PF-R7 and PF-R8 current contract status

- role: reviews
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

PF-R7 is not met. Highest generation 10 is `cancelled` after a scored live of `inconclusive/perception_availability_blocked`; the 18-case G10 bar was not completed and C2 was `not_evaluated`. PF-R8 generation 1 is mailbox-closed against its 2026-09-08 A1-A5 plan at `confidence_threshold` 0.01 (`7b0b41a`). That is not a pass of the current production 0.20 floor. G10 slot-2 carryon misses at 0.036-0.051 sit above the R8 A4 floor and below 0.20.

## Acceptance

- Do not treat PF-R7 G10 cancel as a product pass.
- Do not treat PF-R8 A4 recall 1.000 as current 0.20 availability certification.

## Pointers

- `docs/agents/discuss/2026-09-16_0930_pf-r7-generation10-acceptance-redefinition.md`
- `docs/plans/pf_r7_generation10_acceptance_redefinition.md`
- `docs/status/evidence/platform_free_height/2026-09-16_pfr7_g10/rev_ac66e28bd18be038217a688228acd05a5d916b74/live/verdict.json`
- `docs/agents/discuss/2026-09-07_2039_pf-r8-cargo-detection-availability.md`
- `docs/status/evidence/platform_free_height/2026-09-08_pfr8_recall/RESULT.md`
- `src/luggage_perception/config/semantic_segmenter.yaml`
