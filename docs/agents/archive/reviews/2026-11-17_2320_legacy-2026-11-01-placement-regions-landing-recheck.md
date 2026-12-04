# 2026-11-01 -- 区域集成落点与验收证据复核

- migrated_at: 2026-11-17T23:20:07+08:00
- historical_import: agent-contract-20261117
- historical_note_time: unknown
- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

用户要求复核 Grok 合入报告。当前仍不能安全落主工作区；没有执行 merge、清理、stash、reset、代提交或强制更新。集成已有离线功能证据，但“全部规定功能已验收”需保留节点参数传递覆盖缺口。区域默认关闭、未合入主分支的状态正确。

## Findings

1. **落点已过期。** 本次 master=`dc1ccf76`，集成=`511372b7`；`git rev-list --left-right --count master...511372b7` 返回 `1 10`，`merge-base --is-ancestor master 511372b7` 为否。master 自报告的 `154f5aa7` 新增一次文档/OctoMap评审证据提交，4文件70行，无placement产品变更。即使工作区干净，旧 `git merge --ff-only 511372b7` 现在也不能成功。应在隔离集成分支先合入最新master，核对新增差异后冻结新SHA，再以新落点验收/落主分支；无需rebase。
2. **11路径保护仍必要。** 对 `git diff --name-only 647b39d4^ 647b39d4` 得到的11路径逐一读取当前工作区与两个提交的blob比较：全部工作副本字节等于S1快照；其中solver/node与集成blob不同，另9路径与集成相同。此为当前只读字节核对，不是覆盖授权。owner仍需明确结束在途编辑并处理这组修改，不能由review代清理。
3. **节点双侧参数测试未测节点回调。** `test_placement_regions_s1_combo.py::TestBudgetAndNodePrep::test_node_prepares_both_keyword_groups` 独立调用辅助方法后，直接调用本测试的`wrapped(...)`并主动传入三个关键字；没有调用v1/v2请求回调。因此即使节点删掉某个关键字，该断言仍可能通过。现有帧迁移测试可证明部分节点路径能运行，但不能用这个组合测试声称新增参数确已经两种回调正确转发。需补两种真实回调的桩行为检查：拦截实际模块solver调用，分别断言有效/无效朝向、区域窗与预算值确由节点传递；测试无ROS传输/性能要求。
4. **已有验收证据可保留。** 四场景JSON的success/reason、选中位姿/朝向/评分、histogram及候选数量一致。JUnit对应S1 139 passed+81 subtests、候选168 passed+81 subtests，双方同一失败；seed_chain 5 passed。6个测试函数内确有分辨率/区域开关/朝向参考循环，不是只覆盖6个矩阵格。默认False/0.0确认保留。
5. **历史失败只能限定解释。** live geometry identity成功路径被`ATLAS_IDENTITY_UNVERIFIED: urdf hash missing`阻断，与基线相同可支持“不是新增回归”，不能称该路径已验收。可继续保留not_evaluated及默认关闭合并边界，不要求修无关部署环境；如要宣称完整在线功能通过，必须另有该路径有效样本。

## Next bounded action

维持原任务打开。由原owner只补节点回调参数传递测试、必要的合并引入修复及针对性验证；将当前master的文档增量纳入隔离集成并记录新SHA；S1在途工作由其owner收好后再安全落点。若后续master仅文档变化，可用产品tree一致证据承接已有测试，不为文档增量重复性能/全包战役。出现产品差异则验证受影响功能。不得执行报告中的旧快进命令并强行绕过保护。

本记录是审查结论，未派发新任务或修改已领取合同。没有重新跑全包、性能矩阵、仿真或实机；端到端时间、floor_prior语义及在线生命周期仍是开启前事项。

## Pointers

- `docs/agents/discuss/2026-10-31_2311_placement-regions-merge-grok-g1.md`
- `docs/plans/PLACEMENT_REGIONS_MERGE_GROK_20261031.md`
- `docs/status/evidence/occ_owner_b1/placement_regions_merge/2026-10-31_integration/README.md`
- `docs/status/evidence/occ_owner_b1/placement_regions_merge/2026-10-31_integration/s1_four_scenes.json`
- `docs/status/evidence/occ_owner_b1/placement_regions_merge/2026-10-31_integration/int_four_scenes.json`
- `/tmp/elfin-placement-regions-integration/src/luggage_packing/test/test_placement_regions_s1_combo.py`

## Follow-up — 17a01233

再次只读复核：原包装函数测试已替换为真实 `_handle` / `_handle_v2` 回调调用，并在回调模块 globals 中拦截 solver，检查三个关键字确实存在及其值；原“节点不转发也通过”的缺口已关闭。覆盖范围需精确表述：v1 验证区域开启的非空窗与默认关闭，v2 当前用例区域关闭，验证窗为 None、预算为 1.25、朝向为 None；并非 v2 区域开启的独立实测。线程报告组合文件 6 passed，本次未重跑。

`511372b7..17a01233` 的 src/scripts 差异仅该测试，产品实现无变化，已有功能证据可承接。`dc1ccf76` 确为 `17a01233` 祖先，但本次读取 master 已为 `dcc35d64dbca3bda4a7008999a7b7c1ef2e4f2fe`，master 与集成左右独有提交数为 `3 12`；因此新的固定快进命令也已经过期。`dc1ccf76..master` 仅 agents/plans/OctoMap 证据文档，无 placement 产品变化。

11 个在途路径再次逐字节核对，全部等于 S1 快照，solver/node 仍与集成不同。维持默认关闭、待安全落点的结论。建议等 S1 owner 完成在途工作后，落点前一次性纳入届时 master、核对产品差异与祖先关系再快进，避免每次文档推进都循环重锚和重验。无产品差异无需重复全包或性能矩阵；有产品差异仅验证受影响功能。本次没有更新主分支、改产品或向其他代理发信。

## Historical provenance

Imported from `docs/agents/reviews/2026-11-01_placement-regions-landing-recheck.md`; original SHA-256 `7fbf6d53b79c08ce6b2cae6d0dbeaee580a5cd3633be9edef0e687b094240a47`.
Migration time is not the original work time. Registry: `docs/status/evidence/agent_contract_repair/20261117/imports.json`.

- `historical_note_time`: unknown. Original filename has no HHMM; no explicit note-creation timestamp in original header or linked events. Lifecycle and Git commit times are not note-creation time. New filename records migration time only.
