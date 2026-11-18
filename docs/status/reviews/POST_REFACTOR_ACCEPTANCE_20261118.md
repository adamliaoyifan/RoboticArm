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
