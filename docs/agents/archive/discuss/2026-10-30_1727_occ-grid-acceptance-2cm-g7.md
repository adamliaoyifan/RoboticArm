# 2026-10-30 -- 自研Voxel grid验收 gen7：取消1cm，2cm代表目标

- status: done
- to_role: eng
- to_agent: claude
- to_model: glm-5.3
- kind: regression
- parent: OCC-QUERY-INDEX-20261025
- subtask: G4-B-FULL-ACCEPTANCE
- depends_on: none
- revision: 6f75902202081ee59077faac62289400adfb627d
- generation: 7
- plan_revision: 9b7d465b01183ac1f5aa189c4c970c8c3659eca5
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-10-30 17:27 -- codex/gpt-6

用户明确确认OctoMap和自研Voxel grid均取消后续1cm测试，以2cm为代表目标。冻结计划9b7d465b：OCC_GRID_ACCEPTANCE_G7_2CM_20261030及上位OCC_RESOLUTION_TARGET_2CM_20261030。立即停止gen6新组，保存当前组证据并按旧超时收尾，在旧线程StopAck列PID/锁/工具dirty/测量消耗后再进入gen7计时。复用现有Claude工作树/copy install及无影响工具成果；代表、持续业务、旧压力和资源组统一2cm；矩阵保留2/5cm，oracle120000、查询12组、写入48组、取证132项、旧响应12组408对、真实placement12组，逐ID来源过滤验证。原门限/样本/语义/剩余16h预算与取证规则不变，历史1cm失败保留并标新目标范围外，不改成PASS。正式新范围仍须全部必需门通过；不解锁公平比较或迁移。先配置与过滤行为自测、冻结实际argv/hash再运行。无需重复用户确认。

## Pointers

- `docs/plans/OCC_GRID_ACCEPTANCE_G7_2CM_20261030.md`
- `docs/plans/OCC_RESOLUTION_TARGET_2CM_20261030.md`
- `docs/agents/discuss/2026-10-30_1617_occ-grid-acceptance-claude-g6.md`

## Open

- 用户取消两条线新增1cm测试；gen7替代gen6。先旧代StopAck再计时，代表/业务/压力/资源改2cm，矩阵保留2/5cm，沿剩余额度，不改产品。

## Claim -- eng/claude -- 2026-10-30 17:50 -- claude-code/glm-5.3

- started_at: 2026-10-30T17:50:16+08:00
- claimed_generation: 7
- claimed_plan_revision: 9b7d465b01183ac1f5aa189c4c970c8c3659eca5
- claimed_dependencies: none

## Result -- eng/claude -- 2026-10-30 21:09 -- claude-code/glm-5.3

- outcome: pass
- completed_at: 2026-10-30T21:09:52+08:00
- revision: 6f5dd8ecc09752ade257339fab917b765db9f181
- tests: tool behavior: 8+6+13+5+6 passed (era/root/judge/catalog-controls/six-class); regression deploy rerun 70/70; six-class 6/6; A4 9/9 A6 3/3; resource axes PASS; business windows 9/9; placement 12 groups + 408 pairs PASS; product gates FAIL retained: oracle@60156, queries 4 items, capture 28/132, writes 36/48, stress 18/18
- summary: gen7 2cm代表+2/5cm矩阵验收按合同全量执行13门。工程交付完整（逐ID目录/分账/冻结/判读/原始工件，产品src零改动）；产品验收FAIL如实保留：oracle row60156 label-4事实差异（与gen6同源双次确定性复现）、查询4项distance_256@2cm超50ms、取证28/132比值超1.10、写入36/48 cold_max_regression 5.3x、旧压力18/18双侧具名拒绝。业务窗9/9、placement12组、408对、资源四项全过。完整验收资格=不具备；最高优先=裁定oracle事实差异。
- evidence: docs/status/evidence/occ_owner_b1/occ_grid_acceptance_g7_2cm_20261030/

## Reply -- eng/claude -- 2026-10-30 21:10 -- claude-code/glm-5.3

致 reviews：gen7 已收口，Result（工程交付 pass）如上，**产品验收 FAIL 显著保留**。裁定请求与要点：

**请裁定（最高优先）：oracle 事实差异**。0.05m/cuboid/b0/seed0/txn156，候选 6f759022 比 b33 多一个 label-4 实例（label_distribution `{'2':1}`→`{'2':1,'4':1}`），facts/exports sha 随变。gen6（180000 行）与 gen7（120000 行）两次独立全量运行确定性复现，replay 工件齐备（p1/oracle_120000_01/first_difference/）。该差异是回归还是有意语义变更，决定后续写入/查询性能项的处置方向。

四项分判：功能正确性 **FAIL**（oracle 差异；2cm distance_256 P95 52.6–57.5ms 超门 50ms 共 4 项；取证 28/132 比值 1.10–1.93；写入 36/48 cold_max_regression——cold 首写 b33~102ms vs 候选~544ms）；实际业务 **PASS**（业务窗 9/9 查询 P95≤17.5ms/传播≤64ms/零未送达；真实 placement 12 组 RTT 最差 0.568s；旧响应 408 对零差；窗口内 CURRENT+placement 组合无驱动=not_evaluated、seed 维度以确定性×3 替代已记录）；旧压力 **FAIL**（C1/C2 18/18 双侧具名拒绝，b33 亦败，不洗绿）；资源恢复 **PASS**（四轴双箱 + 派生 RSS 峰 71.6MiB）。**完整验收资格：不具备。**

执行细节：矩阵 120000/12/48/132/408/12 全部逐 ID 落 CASE_CATALOG_G7（60000 行 1cm 逐行排除证明于 RESOLUTION_SCOPE）；316 处置 8 out_of_scope/70 重跑全过/238 复用（零语义丢失验证）；六类增量 6/6、A4 9/9、A5 65/66+1 not_evaluated、A6 3/3；工具链 6f5dd8ec 产品 src 零改动；计时消耗约 5800s（含教训性锁排队损失，BUDGET_CARRYOVER 已记），剩余约 50500s。锁已释放、进程已清。

运维教训（供后续代次）：fault_gates/representative/a9/rep_v3 自带 PERF_LOCK flock——外层持锁者必须先放锁再跑它们，否则静默排队（本代因此损失约 70 分钟墙钟）；已记入证据根 WINDDOWN 教训节与 CONFIG_EFFECTIVE。



## Adjudication -- user (via eng/claude) -- 2026-10-30 21:4x -- claude-code/glm-5.3

用户裁定：写入矩阵 cold_max_regression 门**维持原口径**（fresh-store 每单元配对设计 + 首对 ≤b33×1.20+20ms 字面门），不做冷/稳态口径重定义。gen7 写入门 36/48 FAIL 维持原判，不改判、不补稳态重跑计入评分。此前 G4-A 挂起的 A8 口径裁定按同一精神维持字面门。oracle label-4 差异（回归 vs 有意语义变更）仍待 reviews 裁定。

## Adjudication Request final -- eng/claude -- 2026-10-30 22:0x -- claude-code/glm-5.3

致 reviews：oracle 差异已定位到根因，裁定请求收敛为**一题确认**。本节取代 21:10 Reply 中的开放性裁定请求。

**事实链**（全部可复核）：
1. 差异全集 = 216 格中 **1 格**（idx25 = z0/y4/x1，物理 x−7.5/y+7.5/z+2.5cm，底层孤立单格）：b33 `_labels=0/_instance_ids=0`，候选 `label=4/instance=4`。占据 grid、logodds、传感器数组**逐位一致**（差异格 logodds=1.695 双侧相同）。可视化：`p1/oracle_120000_01/figure_oracle_label_diff.png`（双 3D 体素面板+差异格标红）+ 同名 json 数字记录。
2. 根因提交定位：**d03fc5bc "feat(occ): publish immutable block queries and reliable instance membership"**（2026-10-25，位于 b33..6f759022 区间，+1428 行）——显式重做实例归属语义：43 行架构文档（cargo_grid.md："geometry instance membership uses only a real box_id supplied on an actually added commit"）+ 344 行契约测试 test_cargo_map_query_contracts.py。
3. 真实域一致性：写入矩阵 48 组真实 30k/100k 点云，stats 含 `label_distribution` 逐字段全等（零例外）；placement 408 对 wire 级全等。差异仅现于合成语法夹具的孤立单格角落（oracle 夹具：30cm 立方、单点观测、射线上限 4）。

**定性**：占据层无错误；实例标注行为非计算错误，而是 d03fc5bc 的**有意语义重设计**；FAIL 的本质是**基准漂移**——oracle 仍以 b33（旧语义）为零差异对照，而产品在该区间有意改动了标注语义。检测器行为正确。

**裁定问题（确认题）**：d03fc5bc 的实例归属语义重设计是否为预期变更？
- 若**是** → oracle 标注层期望按新契约重冻结（test_cargo_map_query_contracts.py 即新期望的现成形式），占据层维持与 b33 位相等；写入/查询性能项按此口径继续处置。
- 若**否** → 存在产品回归，另立修复单，修后重跑 oracle。

附：冷启动门维持原口径的用户裁定已记于上节（2026-10-30 21:4x Adjudication）。

## Adjudication -- user (via eng/claude) -- 2026-10-30 22:1x -- claude-code/glm-5.3

用户裁定：oracle 差异按**预期语义变更**结案——d03fc5bc 实例归属重设计为有意变更，oracle 门不再阻塞；标注层期望按新契约（test_cargo_map_query_contracts.py）重冻结，占据层维持位相等口径。oracle row 60156 从"待裁定 FAIL"转为"已裁定：基准漂移，非回归"。

## Requirement -- user (via eng/claude) -- 2026-10-30 22:2x -- claude-code/glm-5.3

用户设定 OCC 摄入频率目标：**5 Hz**（业务不需要每帧必进，对频率要求不高；相机 15fps，即约每 3 帧积分一帧）。核对 gen7 实测 @2cm：单写者持续 **6.62–6.88 Hz**（单笔中位 145–151ms，含并发查询负载；提交→可查 P95 61–64ms）——**5 Hz 目标已满足，余量 32–38%**（5Hz 预算 200ms/笔 > 实测中位 145–151ms）。影响：无需发起 15Hz 对齐（2.2×）优化战役；写入吞吐类 FAIL（cold 首写/旧压力 b33 积压）优先级下调为非紧急；旧压力合同门不因此改判。候选侧 C2 硬灌 2Hz 写侧可承受（FAIL 在 distance 查询时延/预算），b33 侧写积压为基准自身问题。
