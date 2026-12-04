# 2026-11-16 -- 历史工具与旧 IDL 遗留复核

- role: reviews
- agent: codex
- model: gpt-6.1-sol
- cli: codex
- status: done

## Summary

按用户要求只审查、不改行为。基于 cb3513fd 和当前共享 dirty 状态，扫描 2,067 个
文件及 129 个接口，结合 launch/CMake/IDL 依赖/CLI/subprocess/安装文件复核。
找到 6 个没有源码消费者或其他 IDL 依赖的旧接口、3 个只剩旧 reducer 名称字符串的
接口，以及旧 v1 Build/Select 的工具和测试依赖。确认 11 个旧 adapter 调用站点没有
跟上新的来源/几何/显式候选契约；这些不能作为新生产验收入口。报告区分可删死链、
需先拆共享函数的旧模块、显式兼容/G 冻结路线及未接入的研究原型。

没有修改感知、规划、策略、膨胀或 release gap；没有启动 ROS/Gazebo，没有提交或推送。
只新增本轮报告、可重放静态盘点脚本和证据。既有安装旧 flat 模块剩余 0；旧工具/IDL
仍在是明确安装/生成项，不是同一类安装残留。

## Pointers

- `docs/status/reviews/LEGACY_TOOLS_IDL_RESIDUE_20261116.md`
- `docs/status/evidence/legacy_tools_idl_audit/20261116/inventory02.json`
- `docs/status/evidence/legacy_tools_idl_audit/20261116/audit.py`
- `docs/status/reviews/CALL_ROUTE_RETIREMENT_20261116.md`
- `docs/status/evidence/call_route_consolidation/20261116/three_box02/route_census.json`
- `cb3513fd`
