# 2026-11-17 -- 清理过时源码断言并复核验收来源

- role: eng
- agent: codex
- model: gpt-6.1-sol
- cli: codex
- status: open
- base_revision: cb3513fd

## Summary

已完成PF-A1旧函数名/ROS1路径/固定通过门/强制历史脚本断言清理，保留直接接口
AST检查，补真实epoch输入行为测试。42项零失败/错误/skip，CLI工作区通过、注入
线上接口依赖正确拒绝。无生产感知/规划/地图行为变化，未覆盖运行安装或启动仿真。
提交因.git只读尚未完成；实现和验证已完成。

最近完整三箱使用341f0cc3/build08当时更新后的install-production，261项安装
检查及运行环境、profile、节点路径对应，7份关键运行归档源码hash匹配构建回执。
之后两轮IDL是独立/tmp新消息构建+源码测试，不是清理后整链重新验收。

## Pointers

- `docs/status/reviews/SOURCE_AUDIT_PROVENANCE_20261117.md`
- `docs/status/evidence/source_audit_provenance/20261117/manifest.json`
- `docs/status/evidence/source_audit_provenance/20261117/acceptance_provenance.json`
- `docs/agents/discuss/2026-11-17_1006_source-audit-provenance.md`
