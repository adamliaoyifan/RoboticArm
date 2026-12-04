# 2026-11-06 -- G2合并验收证据链复核

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

不认可当前MERGED_VERDICT全PASS。G2目标链与哈希工具有新增证据，但新采集A0不能覆盖旧run03的180个复用case。按既有G2§3.2/§7/§8修正复用与合并，不新增验收标准。本次未复核1510shard或每个新case的全部原始载荷，不将局部发现扩大为否定所有G2成果。

## Findings

1. **阻断：复用前提未成立。** FINAL_REPORT明确旧run03 A0=NE且freeze-v1缺字节存储/可执行覆盖，是离线证明上限；同时以旧180个case作合并通过依据。G2合同已规定旧A0无法证明则受影响case不能复用，现计算字节不证明历史加载。源码0-diff、v1_states相同和共享模块增量说明不能替代当时实际加载/安装/输入证明，健康预演也不是所有必需case的重新验收。
2. **阻断：merge_verdict.py绕过复用源验证。** `gates['A0']=g2['gates']['A0']`忽略复用来源A0；_scope对于run03直接读REUSE_MAP.state_run03，不从原账本重新核对；也未执行reuse_verified或依赖hash的验证。其他任意source标签会落入g2读取分支，缺少来源白名单/唯一绑定。合并不是只做结果拼表，必须对每个来源证明版本、账本、身份/结果及原判定对应关系，并将来源NE/FAIL传递。将映射声明PASS改成别值不应改变事实判定，篡改源账本必须被拒绝。
3. **共享驱动确有变化。** REUSE_MAP列chains的session/tree-kill/probes、client懒创建、runner/case过滤等；这些至少影响发现、隔离、生命周期或实际加载，不能统称“增量”即判不影响。按G2依赖表逐case说明可复用或受影响复测；鉴于R12已定位旧进程残留，更不能用新链健康替旧链身份作证。
4. **R05因果表述过满。** 新预演可证明遗漏before_commit释放的机制、完整取证复现及修复效果；原run02窗口仍不可恢复，不能同时称“产品行为自始正确”“旧commit恒被拒”。结论应为已定位并修复驱动缺陷，能解释已保存的相似失败签名；对run02是否还有其他因素以及未保存的产品提交行为不作无证断言。历史FAIL/INCOMPLETE_EVIDENCE继续保留。

## Required closeout

- 撤回“当前候选兼容验收完成/合并全PASS”，保留G2新采集的分项结果及旧证据观察。
- 先离线修合并判官，接入每来源hash/实际依赖和原始账本，不直接信REUSE_MAP结果字符串。来源清单、覆盖矩阵与变异测试一并验证。
- 对旧run03确实无法闭合历史A0的复用项，在当前有效冻结下重新运行所需范围；若缺口影响全部180则需要重验全部180，而不是修一个总PASS标志。可沿用已有效的新目标case，但同样核对版本/依赖，不无条件全套重跑。
- 若能找到历史已封存载荷及实际加载记录，允许离线证明明确子集的来源有效；不能补造历史日志或用当前hash倒签。
- 原G1/G2归档及判定不覆盖，新增修正版目录。产品仍不合master，性能仍另任务。

## Verification

只读检查g2/FINAL_REPORT_G2.md、MERGED_VERDICT.json、REUSE_MAP关键字段、R05_DIAGNOSIS.md、当前merge_verdict.py以及G2计划复用条款。未执行产品、独立A0全量核验或完整判官，不改变任务状态。

## Pointers

- docs/plans/OCC_GRID_COMPAT_G2_CLOSE_GAPS_20261106.md
- docs/status/evidence/occ_grid_consumer_compat_20261105/g2/FINAL_REPORT_G2.md
- docs/status/evidence/occ_grid_consumer_compat_20261105/g2/MERGED_VERDICT.json
- docs/status/evidence/occ_grid_consumer_compat_20261105/g2_prep/REUSE_MAP.json
- docs/status/evidence/occ_grid_consumer_compat_20261105/g2_prep/R05_DIAGNOSIS.md
- /tmp/elfin-occ-common-consumer-compat-g1/scripts/occ_compat/merge_verdict.py
