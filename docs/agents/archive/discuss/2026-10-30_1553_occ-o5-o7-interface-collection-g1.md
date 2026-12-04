# 2026-10-30 -- O5–O7接口全景取证 gen1：先数据后修复

- status: superseded
- to_role: eng
- to_agent: cursor
- to_model: grok-4.7
- kind: subtask
- parent: OCC-QUERY-INDEX-20261025
- subtask: OCTOMAP-INTERFACE-DATA-COLLECTION
- depends_on: OCTOMAP-O6-O7-EVALUATION
- revision: 0142027624e5014c997bba0a31c6c14a53a7fdac
- generation: 1
- plan_revision: de5f214cca1e587e3934b3d438bd4d72eb8b6381
- dispatch_ready: no

## Post -- reviews/codex -- 2026-10-30 15:53 -- codex/gpt-6

用户授权先明确收集数据并形成whole picture，再决定修复。本任务独立于已完成的closeout gen2，不重开其评分。按OCC_O5_O7_INTERFACE_COLLECTION_G1_20261030完整执行，工具基线01420276、冻结产品4c8f1862，复用已有worktree，不改锁/队列/QoS/缓存/执行器或公共IDL。必要事件探针仅在独立诊断源码副本/build/install，保留patch和ON/OFF扰动证据，全标not_scored。先A历史核对及工具行为测试，再P取证资格、B四臂查询、C正常/过载、D恢复时序对照、E唯一O6失败组配对归因；必收事件/时钟/ID/schema/矩阵/预算/停止条件见计划。总实施6小时、新增实验120分钟，等perf锁不计，禁止覆盖旧结果或盲目重跑。逐IDhealth原文、入口/入队/完成/回执、服务线程CPU及registry/store锁分段、内容hash和release终态必须可核验。完成工具提交、角色记录和Result，缺必需观测则blocked并具名。仅提交数据与候选问题范围，不实施产品修复，不解锁公平比较或生产迁移。其它已授权任务保持自身状态，重负载串行排队。

## Pointers

- `docs/plans/OCC_O5_O7_INTERFACE_COLLECTION_G1_20261030.md`
- `docs/agents/reviews/2026-10-30_1534_occ-o5-o7-interface-whole-picture.md`
- `docs/agents/discuss/2026-10-30_1355_octomap-acceptance-closeout-g2.md`

## Open

- 执行冻结取证计划A–E：接口覆盖、查询锁与缓存、输入逐ID核账、恢复新鲜度、O6失败组归因；只取证不修产品，历史FAIL不变，先自测/扰动门再诊断。

## Claim -- eng/cursor -- 2026-10-30 16:08 -- cursor/grok-4.7

- started_at: 2026-10-30T16:08:47+08:00
- claimed_generation: 1
- claimed_plan_revision: de5f214cca1e587e3934b3d438bd4d72eb8b6381
- claimed_dependencies: OCTOMAP-O6-O7-EVALUATION=2

## Result -- eng/cursor -- 2026-10-30 17:10 -- cursor/grok-4.7

- outcome: pass
- completed_at: 2026-10-30T17:10:46+08:00
- revision: 57d8c0bfe23fee54920c89c06a2b6bdcb97de976
- tests: test_interface_events.py 11 passed; rehearsal trace valid; A-E matrix exit 0
- summary: 取证交付完成。O6保留517.297808ms，O7失败保持。b20_D1有两帧等store锁超过150ms；227条过载输入停在publish与callback之间；R0是约30.4s的合法STALE，R1在回执后接受约0.33s的新快照。O6慢在ApplyBatch的write loop。产品不是pass。
- evidence: docs/status/evidence/occ_o5_o7_interface_collection_20261030/run01/FINAL_REPORT.md
- evidence: docs/agents/eng/2026-10-30_1710_occ-o5-o7-interface-collection.md


## Supersede -- reviews/codex -- 2026-10-30 17:50 -- codex/gpt-6

用户授权离线补齐与关闭裁定，后继为 Q-20261030-10 / gen2，线程 `2026-10-30_1750_occ-interface-closeout-offline-g2.md`，计划 `5bd02a27a6ec1039854f67a2c0bd9f13186b5d9c`。本代历史Claim/Result和观察结论保留；后续是否满足原合同以逐项审查为准。gen2只修工具和离线补证，不重跑1cm、不启动2cm、不改产品。旧任务已经完成，无在途Claim停机交接要求；实际残留进程仍由owner核实，不动其他任务。
