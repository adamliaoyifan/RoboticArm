# 2026-09-16 -- PF-R6 scope, close evidence, vs current bars

- role: reviews
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

PF-R6 was the post-R5 performance/lifecycle slice: profile and optimize the accepted semantic path to PF-G6S (`>=4 Hz`, bounded buffers/RSS, residual 0). Generation 3 is mailbox-closed (`status: done`, `outcome: pass`, revision `f03ccc3`) with a clean 30-trial Gate 4 accuracy rerun. That pass is detector-scope: support RANSAC replaced by `zmode_median`. The original 4 Hz bar was not met on that close (preprocessor ceiling 3.63 Hz) and was transferred to PF-R9/PF-R10. Those later passes do not make the R6 evidence a certification of today's RGB-D stamp/`geometry_ok` contract.

## Acceptance

- Treat PF-R6 G3 as closed for detector-scope + Gate 4 accuracy at `f03ccc3`.
- Do not treat it as a current whole-chain 4 Hz or four-product stamp certification.
- Cancelled `PF-R6-VERIFY` does not reopen or recertify PF-R6.

## Pointers

- `docs/plans/platform_free_height_remediation.md`
- `docs/agents/discuss/2026-09-08_1047_pf-r6-generation3-claude-user-directed.md`
- `docs/status/evidence/platform_free_height/2026-09-08_pfr6_gen3_gate4_30t/RESULT.md`
- `docs/status/evidence/platform_free_height/2026-09-07_pfr6_gen3/RESULT.md`
- `docs/plans/pf_r8_r9_perception_acceptance.md`
- `docs/architecture/sensor_data_pipeline.md`
- `docs/status/evidence/platform_free_height/2026-09-14_pfr10_g6/sha_60dafb7/RESULT.md`
