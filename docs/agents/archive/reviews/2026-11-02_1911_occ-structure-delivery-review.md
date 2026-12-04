# 2026-11-02 -- OCC 结构交付证据复核

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

候选a4ac889e、基线a34472d0；独立worktree干净。认可已提交的结构整理方向，不因1406/1074行要求继续拆分。但不能签署冻结验收完整PASS：性能工具未按常驻worker预热协议执行，证据冻结/消费校验也不完整。性能合同记NOT_EVALUATED，工具协议缺陷需修复。此结论不表示产品已发生性能退化。

## Verified observations

- git diff显示指定ROS1节点删除1040行，mapper移除专用显示代码，列计算统一到cargo_column_math，store投影抽到occupancy_map_projection。
- store apply_update仍在_txn_lock覆盖下调用_apply_locked，投影显式接收快照及附加参数。
- final/pytest.xml记录267个含subtest测试条目、failure/error/skipped均0，与作者180顶层测试报告相容。本轮只解析原报告，没有重跑180测试或30组回放。
- 独立重算final_perf/samples.jsonl的240行：每组每指标30对、15AB/15BA；四组时间比0.891646/1.019796/0.896294/1.002742，分配峰比0.721786/0.722042/0.676217/0.676265，与summary一致。这只验证算术，不验证运行协议。

## Required corrections

1. **性能worker与预热协议不符。** scripts/occ_structure/surface_perf.py的spawn每次subprocess.run新Python；once构造mapper后只调用一次surface_columns即退出。前三次预热在已经退出的进程中执行，不会预热计分worker。冻结口径第4节要求A/B常驻worker内3次预热再30对计分。A/A还先完成30次left再完成30次right，不是同一AB/BA交替协议。probe仅在单独的基线进程执行，未覆盖候选测量worker。不能把此数据改名后代签原稳态门。

   有界修复：产品保持a4ac889e，工具另提交；每组每指标用A/B各一个常驻worker，导入和构造在计时外，同一worker内预热3次、计分30次、15AB/15BA；A/A同程序；各内存worker自检buffer捕获。逐样本记录PID/版本/序号、A/A原始样本、probe及退出状态。先用短窗验证PID稳定、计分发生在同进程预热之后，再按既定四组重测。不要重跑无关产品测试或大型O5–O9。

2. **冻结及失败保存不足。** 检查到的t_freeze/MANIFEST.json只有baseline/head、环境、yaw_sha256和product_blob_hashes，没有序列期望JSON/NPZ和工具输入的完整SHA256清单；compare_candidate.py不校验manifest/hash，并在元数据不匹配时把.actual.json写进expected目录。数组不匹配只打印字段名，未保存候选载荷。违反只读基线、失败可重放要求。

   有界修复：基线期望不重算、不覆盖；补独立归档manifest，明确是交付后补充校验，不能声称它证明历史不可变。比较器先核验工具/输入/期望hash与完整组/步骤清单，实际及差异写新candidate run目录。修改后的比较器重跑行为对照一次，并用临时证据副本篡改一个期望字节证明被拒绝、原基线不被写入。不得将篡改副本作为正式期望。完整报告区分原始运行和补验证时间/版本。

原始性能样本及报告保留，不盲目覆盖。允许工具修复后引用产品SHA及精确产品文件hash不变，无需为了工具变更重算全部产品验收。不得以工具修复为由继续调整产品或缩减原门。

## Scope and evidence

本轮是源码/证据审查和现有数字复算，不是新的性能/实验失败运行；没有启动性能计时、仿真或运动，没有修改产品/原始证据。后续双后端集成仍需等两线完成并验证共同使用方兼容，未授权合入master。

## Pointers

- docs/plans/OCC_STRUCTURE_OPTIMIZE_ACCEPTANCE_20261102.md
- docs/agents/discuss/2026-11-02_1744_occ-structure-optimize-review.md
- /tmp/elfin-occ-structure-optimize/scripts/occ_structure/surface_perf.py
- /tmp/elfin-occ-structure-optimize/scripts/occ_structure/compare_candidate.py
- /tmp/elfin-occ-structure-optimize/docs/status/evidence/occ_structure_optimize_20261102/final/FINAL_REPORT.md
- /tmp/elfin-occ-structure-optimize/docs/status/evidence/occ_structure_optimize_20261102/final_perf/samples.jsonl
- a4ac889e
