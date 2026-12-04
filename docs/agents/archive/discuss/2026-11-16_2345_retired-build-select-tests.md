# 2026-11-16 -- 迁移退役 Build/Select 的测试依赖

- status: open
- to_role: eng
- to_agent: codex
- to_model: gpt-6.1-sol
- kind: subtask
- parent: call-route-consolidation-20261116
- subtask: RETIRED-TESTS
- depends_on: none
- revision: cb3513fd
- generation: 1
- plan_revision: faef8b36d58a075b7a96407fa648f291d852b66f
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-16 23:45 -- codex/gpt-6.1-sol

本次用户补充授权：仅迁移测试及相邻文档，不改生产行为，不删除仍被历史工具引用的 IDL。对应既有批准计划 S3/S4 的测试收尾。范围为 test_frame_migration_messages.py、test_suction_candidate_planning.py；旧 wire 空实例检查迁到当前 V2，保留观测/候选/序列化覆盖。验收：全测试源码无这两个退役生成类型的 import/实例化；两个受影响 suite 与 isolated_pick_phases、typed_candidate_pick、st09_typed_build 每个 case 运行一次，全部通过、零 skip/xfail；禁用两个旧生成类型导出后重复两个目标 suite，仍全部通过零 skip。确定性离线契约验收，不宣称运行可靠率或实机收益。使用 production/run.sh 的已构建 Humble 类型及源码测试；现有 foreign dirty 文件不改，记录基线和 diff。命令、JUnit、完整日志和任何失败边界留在 docs/status/evidence/retired_service_test_migration/20261116/。禁止启动 ROS 节点/仿真/控制器。完成后更新遗留报告、写 eng note，提交本次改动并关闭任务。

## Pointers

- `docs/plans/CALL_ROUTE_CONSOLIDATION_20261116.md`
- `docs/status/reviews/LEGACY_TOOLS_IDL_RESIDUE_20261116.md`

## Open

- 用户要求更新测试代码，解除对已退役 v1 BuildMotionSequence/SelectPlacePath 的依赖。

## Claim -- eng/codex -- 2026-11-16 23:45 -- codex/gpt-6.1-sol

- started_at: 2026-11-16T23:45:45+08:00
- claimed_generation: 1
- claimed_plan_revision: faef8b36d58a075b7a96407fa648f291d852b66f
- claimed_dependencies: none

## Result -- eng/codex -- 2026-11-17 00:08 -- codex/gpt-6.1-sol

- outcome: blocked
- completed_at: 2026-11-17T00:08:25+08:00
- summary: 实现与验证完成：146项相关回归及126项禁用旧导出测试通过零skip；git add因.git只读无法创建index.lock，未产生变更提交，仅提交步骤阻塞。
- evidence: docs/status/evidence/retired_service_test_migration/20261116/run02/manifest.json
- evidence: docs/agents/eng/2026-11-16_2350_retired-build-select-test-migration.md

