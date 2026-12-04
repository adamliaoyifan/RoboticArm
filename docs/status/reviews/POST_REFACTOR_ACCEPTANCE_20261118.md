# 重构后 O/RGB-D 只读验收 — 收口索引（2026-11-18）

> GEN2（Q-20261118-3，attempt02）追加见文末"GEN2 收口"节；gen1 内容保留不动。

- 任务：Q-20261118-1 / POST-REFACTOR-ACCEPTANCE-20261118 / O-RGBD-INTEGRATION gen1
- 执行：test / claude / glm-5.3（claude-code），claim 2026-11-18T11:15:43+08:00
- 计划：`docs/plans/POST_REFACTOR_ACCEPTANCE_20261118.md` @ `4a5e2d08`；基线 `e0fd763b`；HEAD `5522e812`
- 证据根：`docs/status/evidence/post_refactor_acceptance/20261118/attempt01/`
  （REPORT.md / summary.json / ARTIFACT_MANIFEST.sha256 1248+ 文件逐项 SHA-256）

## 判定：fail / incomplete（未写 PASS_SCOPED_O_RGBD_THREE_BOX）

| CP | 判定 | 一句话 |
|---|---|---|
| CP0 | pass | 输入/环境/依赖闭包冻结完整，槽位空闲，基线以来仅 docs 新增 |
| CP1 | pass | build exit0 + install 261/261 + 6/6 import 字节一致 + 12/12 退役 IDL 无活动导出 |
| CP2 | **fail** | 393 收集=执行，10 failed / 386 passed / 0 skip，全在 test_frame_contracts.py |
| CP3 | pass | observer-native 11/11、0 skip、46 组 CDR 请求/响应可关联、无残留 |
| CP4 | fail_partial | frame baseline/migration exit1（F19）；pick show-args exit1（先在缺陷）；其余过 |
| CP5/CP6 | not_evaluated | CP2 前置阻断，预演 0/1、正式三箱 0/1、产品样本 0/3 未消耗 |

## 已证实缺陷（待维护者修复后重派新一代）

**CONFIRMED-1**：frame-contract inventory 仍指向本分支已删除的
`src/luggage_msgs/srv/VerifyPlacedBox.srv` → checker 载入即 `ValueError: F19: invalid source pointer`，
50 个几何案例 0 执行；同时打死 CP2 固定集中 10 个用例。属 call-route/IDL 清理与治理数据不同步，
非 O/RGB-D 运行路径缺陷（CP3 原生链全绿佐证）。可离线复现，无需仿真。

## 可疑项（记录未处置）

- SUSPECT-CP1-1：install-production 内 11 个昨日 `*.pre_current_20261117_1247` 备份前缀（含退役 IDL），
  已证实不可达（枚举标记名不匹配、零引用、import 全解析当前前缀），建议清理。
- SUSPECT-CP4-2：hardware_pick.launch.py 引用早已移除的 `elfin_trajectory_executor`（基线前即缺）。
- SUSPECT-CP0-3：他人任务 102 项 dirty（含 pydeps-frozen 型变）仅归档未触碰。

## 重派建议

修复 CONFIRMED-1（更新 inventory 指针）并 commit 后，由 reviews 以新基线+新一代计划重启验收；
本 attempt 的 CP0/CP1/CP3 证据可作为新代的部分只读基线引用（需 reviews 裁定），CP2/CP4 需整门重跑。

## GEN2 收口（Q-20261118-3，attempt02，2026-11-18 13:02–13:5x）

- 修复闭环：81840996（F19/F24 inventory 指针）验证生效——CP2 **394/394 父用例 0 失败 0 skip**
  （旧 393+新官方 CLI 拒绝用例精确匹配）、frame baseline **exit0 50/50**、migration 预期 exit2 拒付
  （pending 27）。CP3 凭完整身份证明**复用** gen1 11/11（new_runs=0；可执行/observer/fixture 源字节
  全等，gen1→gen2 源漂移仅 test_frame_contracts.py）。CP4 其余：call_routes/packing/prepare 过；
  hardware_pick 仍败于先在缺失 elfin_trajectory_executor（不阻断仿真，债务保留）。
- **阻断点：CP5 启动预演**（1/1 预算）：`CONTROLLER_MANAGER_SERVICE_UNAVAILABLE after 45s`，
  签名 `connected to service!!` + `Received URDF`=0 —— sim-lifecycle.mdc 记录的 gz_ros2_control
  ~1/20 已知竞态，**非重构回归**（桥/实体/世界/RSP 均正常）。合同 rehearsal=1、no retry → 不重跑；
  capture_complete=true、零残留、三箱样本 0/3 未消耗。
- 总判定 **fail/incomplete**（blocked Result）：PASS_SCOPED_O_RGBD_THREE_BOX 未产生。
- 证据：`docs/status/evidence/post_refactor_acceptance/20261118/attempt02/`（REPORT.md/summary.json/
  identity_proof.json/startup01/ARTIFACT_MANIFEST.sha256 862 文件）。
- 重派建议：新代直接 relaunch 预演消耗竞态后进入三箱（输入身份已由本代全部冻结归档）；
  hardware executor 债务与全局迁移 pending 继续单列，不得因仿真通过而晋升为通过。

## GEN3 -- prerequisite repair and read-only redispatch (2026-11-18)

Repair df5c4e5e revalidated the existing F19/F24 and PF-A1 retirement changes,
added a production wall-clock rehearsal coordinator, and updated the existing
regression skill. Evidence/base: 2d07d1b7. Offline controls passed; the underlying
vendor startup race remains unisolated and no new live result is claimed.

Frozen plan: `docs/plans/POST_REFACTOR_ACCEPTANCE_G3_20261118.md` at
4381bea480f4f1006379e0a1119157f9e35fabad. Dispatch Q-20261118-5 to
claude/glm-5.3; queued file-based, awaiting old-generation stop acknowledgement
and gen3 claim. 455 fixed parent cases; wall-clock startup, one scored campaign;
no edits to certified source/tests/config/tools/thresholds by the evaluator.
Scoped O/RGB-D qualification and whole-project hardware/migration debts are
reported separately. Original gen2 blocked verdict and attempt02 stay unchanged.

Pointers: `docs/agents/discuss/2026-11-18_1357_post-refactor-acceptance-claude-g3.md`,
`docs/status/evidence/post_refactor_acceptance/20261118/dispatch_g3.json`,
`docs/agents/reviews/2026-11-18_1357_post-refactor-acceptance-g3.md`.

## GEN3 收口（Q-20261118-5，attempt03，2026-11-18 14:04–14:3x）

- 修复链闭环：df5c4e5e（rehearsal.py 协调器+SIMULATION.md/技能文档）全代生效——CP0
  2627/2629 一致+3 修复文件字节=verification.json；CP1 261/261+6/6+12/12；CP2 **455/455
  父用例 0 失败**（收集=期望集合相等，153 subtests）；CP3 复用 gen1 11/11（新身份证明
  all_equal=true，new_runs=0）；CP4 baseline 50/50+migration 拒付 pending 27。
- **CP5 预演 pass**：STARTUP_READY 1/1 尝试 35.2s，已知 gz_ros2_control URDF 竞态未发生，
  retry 机制武装未用；scored_units=0；observer 唯一 owner/rgbd/采集完整/零残留。
- **CP6 三箱 fail**：441.3s；**箱1 全链 COMPLETE**（含 attach/carry/place/release/finalize，
  execute 169.1s，plan_digest d3fabd91…，map_epoch2 rev116）；**箱2 execution_failed@CARRY：
  RIGID_PLUGIN_LOAD_UNCONFIRMED**（rigid_attachment.py:70 entity/system/add 未回 true，
  空响应/2s 超时；同会话箱1 attach 成功；分类 unknown，仅记录症状）；箱3 unattempted。
  driver 阶段已开始=计分预算已耗，无重试。次级：失败窗 map 边界采集
  OBSERVER_RESPONSE_IDENTITY_OR_VALIDITY_MISMATCH（G3-SUSPECT-1）。
- 判定：**scoped fail（1/3）**；PASS_SCOPED_O_RGBD_THREE_BOX 未产生。whole_project=incomplete
  （hardware executor/迁移 pending 27/备份前缀债务保留）。全战役保护集漂移=0。
- 证据：attempt03/（REPORT/summary/per_box/timing/protection_set_final/
  ARTIFACT_MANIFEST.sha256 4616 文件）。
- 重派建议：维护者先裁定箱2 CARRY 故因（gz service 注入超时 vs 其他）；新代预演输入身份
  沿用 attempt03/inputs，计分战役沿用冻结命令；避免以"URDF 症状相似"作根因结论。

## GEN4 收口（Q-20261118-7，attempt04，2026-11-18 19:30–19:57，test/claude）

- 基础=修复 9e8781fa（HEAD c4b72876 仅 +9 条 docs 路径，已记录）；只读执行
  POST_REFACTOR_ACCEPTANCE_G4_20261118.md；attempt01-03 原样保留。
- **CP0-CP5 全过**：CP0 2191/2191 字节=build04 canonical、DEPS 14666/14666、
  helper+61 so 冻结、脏集关系=声明修复；CP1 build exit0 + 264/264 + 12/12 退役 IDL
  缺席；CP2 冻结 515 父身份 collect+执行 JUnit 双重精确相等、0 失败、153 子测试；
  CP3 复用 attempt01 观测（新身份证明 all_equal、11 例/383 记录/46 对与计划陈述
  精确一致、new_runs=0）；CP4 baseline 50/50+migration 27 pending+call_routes 0
  （hardware_pick exit1 维持存量债务、不在所选组合）；CP5 STARTUP_READY 1/1、
  零计分、捕获完整、零残留。
- **CP6 fail/incomplete（909.6s，单次计分已耗、未重试）**：driver 侧
  **THREE_BOX_PASS**——3/3 箱 COMPLETE、14/14 阶段 pass；**附着修复成立**：每箱
  恰一次 injection_submit+确认（49/68 + 各箱子实体）、NATIVE_JOINT attach/detach
  全 CONFIRMED（helper 0.68–1.11s ≪ 12s/9s 共享界）、released 身份=确认关节；
  GEN3 箱2 RIGID_PLUGIN_LOAD_UNCONFIRMED 未复发。**runner 侧 exit1 INCOMPLETE**：
  箱3 选中吸附输入采集快照 1s 环内缺 `/luggage/preprocessed/camera/color/image`
  （selected_acquisition_complete=false）→ 审计 SELECTED_ACQUISITION_INCOMPLETE +
  SELECTED_RAW_ACQUISITION_MISSING（盘上 case-002 身份虽匹配 gen6@498.697s 但不能
  替代快照权威）→ missing=["exact selected suction inputs"]。色彩流缺口底层原因
  存档不可定（无发布端 trace），记 unknown，不得推断拥塞。
- 判定：scoped **FAIL_INCOMPLETE**（无 PASS_SCOPED_O_RGBD_THREE_BOX；driver 三箱
  成功仅作观测）；whole_project=incomplete（hardware executor/迁移 pending 27 债务
  保留）。全代零产品缺陷症状：0 附着拒绝/0 unknown 持留/0 捕获丢帧/0 残留。
- 证据：attempt04/（REPORT/summary/per_box/timing/issue_ledger/
  ARTIFACT_MANIFEST.sha256 8554 文件，1.3GiB）；role note
  docs/agents/test/2026-11-18_1930_post-refactor-acceptance-claude-g4.md。
- 重派建议：维护者裁定 (1) 色彩图像环缺口根因（需发布端记录）；(2) "已捕获但不可
  join"用例的审计权威规则；(3) 重评分须新代新世界。
