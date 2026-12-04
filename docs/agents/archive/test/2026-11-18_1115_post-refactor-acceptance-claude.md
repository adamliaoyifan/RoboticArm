# 2026-11-18 -- 重构后 O/RGB-D 只读验收（CP0-CP7）

- role: test
- agent: claude
- model: glm-5.3
- cli: claude-code
- status: done
- outcome: blocked
- parent: POST-REFACTOR-ACCEPTANCE-20261118
- subtask: O-RGBD-INTEGRATION
- thread: 2026-11-18_1111_post-refactor-acceptance-claude-g1.md
- revision: 5522e812（HEAD，基线 e0fd763b 以来仅 docs 新增）
- plan_revision: 4a5e2d08（工作树计划字节一致已核验）

## Summary

只读执行 CP0-CP7：CP0 冻结（树清单 4283 项+dirty 实内容归档，槽位空闲）、CP1 全过
（build exit0/manifest 绿、install 261/261、6/6 生产 import 字节一致、12/12 退役 IDL 无活动导出）、
CP2 **fail**（393 收集=执行精确一致；10 failed / 386 passed / 0 error / 0 skip，全部
test_frame_contracts.py；根因 F19 invalid source pointer → 本分支删除的 VerifyPlacedBox.srv）、
CP3 全过（observer-native 11/11、0 skip、46 组请求/响应 CDR 关联、无残留进程）、CP4 部分失败
（frame baseline/migration exit1 同根因、0/50 案例执行；hardware_pick show-args exit1 缺
elfin_trajectory_executor 为基线前遗留；call_routes 与 packing/prepare show-args 过）。
CP2 后果条款 → CP5 预演与 CP6 三箱**未运行**（预算 0/1、0/1，产品样本 0/3），not_evaluated。
全程零源码/配置/阈值修改（各 CP 保护集 diff=0）。总判定 fail/incomplete，未写
PASS_SCOPED_O_RGBD_THREE_BOX，以 blocked 收口待 reviews 复核。

关键新发现（除派发已知项）：CONFIRMED-1 治理清单指向已删 IDL（需修复后新代重跑）；
SUSPECT-CP1-1 install 内 11 个 pre_current 备份前缀（证实不可达，建议清理）。

## Verification

- 构建回执：`attempt01/build/manifest.json`（passed=true, concurrent_changes=[]）
- 安装检查：`attempt01/install.json`（261/261）
- CP2：`attempt01/offline/junit.xml`（10 failed/386 passed）、`failed_ids.txt`、逐用例 `junit_cases.json`
- CP3：`attempt01/native/junit.xml`（11/11）、`native/owner/manifest.json`（CDR 关联）
- CP4：`attempt01/frame-baseline|frame-migration/`、`diagnostics/call_routes.json`、`cp4_showargs_*.log`
- 汇总：`attempt01/REPORT.md`、`summary.json`、`ARTIFACT_MANIFEST.sha256`（1250 文件）
- 索引：`docs/status/reviews/POST_REFACTOR_ACCEPTANCE_20261118.md`

## Pointers

- `docs/status/evidence/post_refactor_acceptance/20261118/attempt01/summary.json`
- `docs/agents/discuss/2026-11-18_1111_post-refactor-acceptance-claude-g1.md`
- `docs/status/reviews/FRAME_INVENTORY_RETIREMENT_REPAIR_20261118.md`

Reviews normalized role-note metadata only; acceptance remains blocked. The
original note is retained in the repair evidence. The linked review records
counting and CP4 execution corrections without changing original run artifacts.
