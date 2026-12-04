# 2026-11-17 -- 清理过时源码检查并复核验收产物来源

- status: open
- to_role: eng
- to_agent: codex
- to_model: gpt-6.1-sol
- kind: subtask
- parent: call-route-consolidation-20261116
- subtask: SOURCE-AUDIT-PROVENANCE
- depends_on: none
- revision: cb3513fd
- generation: 1
- plan_revision: faef8b36d58a075b7a96407fa648f291d852b66f
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-17 10:06 -- codex/gpt-6.1-sol

用户直接授权源码检查清理。范围：PF-A1审计器、专属测试和当前epoch行为测试；调查活动检查对已退役原型/IDL/ROS1路径的引用，未使用的名称与固定真假门去除。仍有意义的GetCurrentBox直接接口边界用Python AST检测，不承诺完整数据流证明。验收：审计器workspace命令退出0；受影响审计/epoch测试一次全部通过零skip；注入实际禁用接口导入/别名引用必须拒绝，仿真后端同输入不阻塞，注释字符串不能误判；最小CLI通过/拒绝各一次，拒绝日志留存。来源复核只读解析build08/install08/three_box02记录及实际路径，不重跑仿真，不覆盖install-production，不改生产规划/感知行为。证据docs/status/evidence/source_audit_provenance/20261117/。共享dirty保留，.git只读则只有提交步骤阻塞。

## Pointers

- `docs/status/reviews/CALL_ROUTE_RETIREMENT_20261116.md`
- `docs/status/reviews/LEGACY_CLEANUP_DESIGN_PURPOSE_20261116.md`

## Open

- 移除PF-A1旧结构和函数名断言，保留有效输入边界检查；核对最近完整验收及IDL清理测试实际加载路径。

## Claim -- eng/codex -- 2026-11-17 10:06 -- codex/gpt-6.1-sol

- started_at: 2026-11-17T10:06:17+08:00
- claimed_generation: 1
- claimed_plan_revision: faef8b36d58a075b7a96407fa648f291d852b66f
- claimed_dependencies: none

## Result -- eng/codex -- 2026-11-17 10:17 -- codex/gpt-6.1-sol

- outcome: blocked
- completed_at: 2026-11-17T10:17:02+08:00
- summary: 实现与验证完成：PF-A1旧函数名/不存在ROS1路径/固定通过门及强制历史工具断言已移除；AST正反例及epoch测试42项通过，工作区CLI0、注入禁用接口CLI1符合预期。复核最终三箱使用当时更新的install-production/build08，7份源码hash匹配；后续IDL为独立/tmp消息测试。唯一未完成步骤为.git只读导致无法提交。
- evidence: docs/status/evidence/source_audit_provenance/20261117/manifest.json
- evidence: docs/status/reviews/SOURCE_AUDIT_PROVENANCE_20261117.md
- evidence: docs/agents/eng/2026-11-17_1014_source-audit-provenance.md

