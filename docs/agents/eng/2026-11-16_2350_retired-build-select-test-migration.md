# 2026-11-16 -- 退役 Build/Select 测试迁移

- historical_status: blocked
- role: eng
- agent: codex
- model: gpt-6.1-sol
- cli: codex
- status: open
- base_revision: cb3513fd
## Summary

用户要求实际更新测试，解除对退役服务的依赖。两个目标文件已改用当前 V2 类型，
保留候选身份/观测和序列化覆盖；没有删除历史工具仍消费的 IDL，没有改生产行为。

## Verification

相关5个suite一次运行146项全部通过，零失败/错误/跳过；禁止从生成包获取旧
BuildMotionSequence/SelectPlacePath 后，两个目标suite的126项仍全部通过、零跳过，
guard未记录旧类型请求。所有测试源码未发现这两个退役类型的 import/实例化。
这是离线契约验证，不代表实机或整链运行可靠率。

run01在pytest收集阶段因共享感知fixture路径缺失失败，保留完整log/JUnit/diff和
diagnosis；仅修复验证runner的显式fixture路径并禁用无关launch_testing自动发现，
run02通过，没有放宽测试断言。

源码和验证已完成；提交尚未完成。实际 git add 因 `.git/index.lock` 所在文件系统
只读被拒绝，未产生提交。后续新消息包的干净构建也验证了这五套 suite 的146项，
见 legacy_cleanup/20261116/tests02.xml；本任务没有把基线提交当成变更提交。

## Pointers

- `src/luggage_planning/test/test_frame_migration_messages.py`
- `src/luggage_planning/test/test_suction_candidate_planning.py`
- `docs/status/reviews/CALL_ROUTE_RETIREMENT_20261116.md`
- `docs/status/evidence/retired_service_test_migration/20261116/run02/manifest.json`
- `docs/agents/discuss/2026-11-16_2345_retired-build-select-tests.md`
