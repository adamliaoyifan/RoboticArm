# 2026-10-29 -- ApplyBatch 冻结版本代表评测

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done
- parent: OCC-QUERY-INDEX-20261025
- subtask: OCTOMAP-APPLY-EVALUATION
- base_revision: 4c8f1862ec357cb01616f4b04be636227461cf44
- started_at: 2026-10-29T19:21:29+08:00
- completed_at: 2026-10-29T20:21:00+08:00

## Summary

在冻结产品 `4c8f1862` 上复测 ApplyBatch。12 个 Off 配对、120 个冷启动查询对、4 个 Stages 对和 4 个资源窗都完成。概率与查询摘要一致。代表延迟门限在本矩阵通过。产品验收未评估。

## Requirement

- 不改产品、不新建 worktree、不改门限。
- 候选与基线都从 git archive 构建。工具提交单独记录，不冒充产品 SHA。
- 30k integrate P95 ≤500 ms，100k ≤2000 ms；查询 P95 ≤100 ms。首次查询与缓存查询分开。

## Changed

- `src/uld_occ_observer/test/benchmark/fusion_benchmark.py`
- `src/uld_occ_observer/test/benchmark/fusion_report.py`
- `src/uld_occ_observer/test/test_fusion_benchmark.py`

产品源码未改。工具提交 `8efdcecc1b93e78a7e2d38a6e396633c66dc5a88`。

## Verification

- 候选 CTest 4/4。OBSERVER_PROFILE_CLI 指向候选时 pytest 50 passed。
- `paired_off` 12/12 complete，canonical 与内容摘要一致，候选门限全部 within_reference。
- `cold` 120/120 complete。四组首次 surface P95 27.3–29.4 ms，第二次约 0.0006 ms。
- `stages` 四对 low_perturbation，主导 ApplyBatch。`memory` 四组 Off RSS/CPU/树字节已记录。
- 测量墙钟 2121.4 s。评分进程已退出。

## Result

- pass at `8efdcecc1b93e78a7e2d38a6e396633c66dc5a88` for the tool closeout.
- 被测产品仍是 `4c8f1862ec357cb01616f4b04be636227461cf44`。代表矩阵通过不等于产品验收通过。

## Pointers

- `docs/plans/OCC_APPLY_BATCH_EVALUATION_G1_20261029.md`
- `docs/agents/discuss/2026-10-29_1917_occ-apply-evaluation-g1.md`
- `docs/status/evidence/occ_owner_b1/occ_apply_evaluation_20261029/run01/FINAL_REPORT.md`
- `docs/status/evidence/occ_owner_b1/occ_apply_evaluation_20261029/run01/VERSIONS.json`
