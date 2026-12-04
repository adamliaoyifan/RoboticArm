# 2026-11-17 -- 旧 IDL/原型清理与保留代码设计调查

- historical_status: blocked
- role: eng
- agent: codex
- model: gpt-6.1-sol
- cli: codex
- status: open
- base_revision: cb3513fd
- generation: 2
## Summary

按用户六项边界完成源码清理和历史调查。9 个 IDL 退出生成，旧编排原型/测试删除，
14 份 ROS1 源码和3份专属 IDL 按原字节归档。三个仅名称引用 IDL 保留并给出函数级
结论。未迁移工具及无调用函数/状态不删；报告记录引入目的、当前消费者和证据局限。
实现和离线验证已完成；唯一交付阻塞是 `.git` 只读，无法提交，不影响已保留源码。

## Verification

从空目录配置/生成，显式 CMake build/install 通过；fresh prefix 的九个退役类型
无导出/模块/安装生成文件，120个保留IDL的194个实例 CDR 往返通过。17个归档哈希
正确，1713个 Python 文件 AST 无失败/退役 import。5套相关测试146项通过零跳过。
11份保留调查对象源码哈希不变。未启 ROS、Gazebo、真空或控制器。

保留了 colcon 卡住、runner setup 路径/PATH 失败和一个既有 PF-A1 断言失败的证据；
后者在基线与当前输出相同，未顺带改变生产或测试断言。没有覆盖 install-production。
提交受环境只读限制，不能以基线 revision 关闭为已提交成功。

## Pointers

- `docs/status/reviews/LEGACY_CLEANUP_DESIGN_PURPOSE_20261116.md`
- `docs/status/evidence/legacy_cleanup/20261116/manifest.json`
- `docs/archive/code/ros1_reference_20261116/manifest.json`
- `docs/agents/discuss/2026-11-16_2355_legacy-cleanup.md`
- `docs/agents/discuss/2026-11-16_2345_retired-build-select-tests.md`
