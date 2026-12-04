# 2026-11-04 -- OCC 双后端进展及比较前置工作

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

截至本次仓库读取，自研结构整理保持PASS；OctoMap最新已签收完整集成结果仍为gen3的INTEGRATION FAIL，但后继gen4已推进到arm4 L判官pass及integ_run03部分产物。不能把历史失败直接描述成最新代码未修，也不能用局部pass代签最新整体PASS。未启动评测、未改变既有验收或合入。

## Current state

- 自研：/tmp/elfin-occ-structure-optimize，agent/eng/occ-structure-optimize，HEAD18fa18ce；产品a4ac889e，既有结构G1–G6通过，干净。其surface_columns局部A/B是重构前后比较，不是自研与OctoMap比较，不重开该验收。
- OctoMap：/tmp/elfin-occ-reset-g1，agent/eng/occ-reset-validity-impl，HEAD cbdd5364。gen4增加调度采集、R恢复/负载门、validity历史捕获和ownership证据修复；run_formal.sh仍有未提交修改。当前不是可直接冻结比较的干净交付树。
- 已审查gen3候选01dabbb0的O9、V1–V3、P/H通过；L单次调度迟到107.145ms超过50ms，R负载混入非20箱帧，恢复回执/health/锁及部分状态轨迹证据不足。bd53d065为工程完整收口，不是产品通过。
- 后继gen4_arm4的l_plan_verdict为status=pass、problems=[]，但summary formal_pass=false；该局部门不能代签整个正式集成。integ_run03/reset_v1v3/verdict.json已pass、problems=[]，已有O9输出和P/H/L阶段日志；本次未找到该run完整最终报告，不能断言整个run完成或当前仍在运行。
- master为c9506893；a4ac889e与cbdd5364均不是master祖先。两线仍未合入。

## Remaining comparison work

1. 确认OctoMap run03最终交付/失败/未评项和准确产品、工具、install版本；保留gen3历史。诊断比较不强制所有产品门先PASS，但正式选型/共同集成不能隐去既有功能缺口。
2. 重绑旧OCC_END_TO_END_BACKEND_EVALUATION_20261030的双方版本与实际公共能力。旧grid=6f759022、OctoMap=4c8f1862已不是本次目标，旧文档还不接OctoMap ComputePlacement；后继free-space合同已有桥接，需按新实现列实际可比查询，不能照旧计划盲跑。
3. 冻结共同depth点云、采集时间/TF/射线原点、裁剪、分辨率和两侧状态历史。旧方案已定义共同全射线与部署配置两种口径，沿用而不新增指标。共同查询只比较同语义和同工作量；概率/摘要不要求逐字相同，unknown不得冒充free。已有工具定向适配，不整分支混合产品。
4. 按同机/同负载/同公共输出做独立install回放对照，报告端到端更新、完整查询、CPU/内存及正确性差异；两侧配置和失败留分母。无需先合master。实机目标先录同一段真实depth+TF回放，之后在线测试；未指定硬件/数据时不能宣称已有实机可比结论。
5. 用户要求的所有使用方兼容是共同集成门：核实每个实际consumer对两后端的surface/ROI/known-free、身份/新鲜度/reset和失败语义，补缺口并跑同套消费测试。现有OctoMap placement桥接/门控不能证明所有使用方已兼容。待双方确认后在独立集成分支收敛、回归、再合master。

以上是现有目标的剩余工作清单，不派发新campaign、不增加已冻结验收门，也不要求为做局部对比重跑自研结构验收。

## Pointers

- docs/agents/reviews/2026-11-02_2001_occ-structure-final-acceptance.md
- docs/agents/reviews/2026-11-04_1103_octomap-integ-gen3-closeout.md
- docs/agents/reviews/2026-11-04_1118_octomap-gen4-plan-review.md
- docs/plans/OCC_END_TO_END_BACKEND_EVALUATION_20261030.md
- docs/plans/OCC_SURFACE_FREESPACE_FINAL_DELIVERY_20261101.md
- /tmp/elfin-occ-reset-g1/docs/status/evidence/occ_reset_validity_20261103/gen4_arm4/l_plan_verdict.json
- /tmp/elfin-occ-reset-g1/docs/status/evidence/occ_reset_validity_20261103/integ_run03/reset_v1v3/verdict.json
