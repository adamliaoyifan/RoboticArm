# 2026-11-26 -- Worktree 合入 master 分类复核

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

35 是清理前登记数，当前 28。按 Git 提交包含关系：5 个 tip 已在 master、16 个包含于当前开发主线但尚未在 master、7 个非当前主线祖先。后者进一步查 patch-id：视角恢复已等价合入 master，余下 6 个分支分别为旧硬件 dry-run 修复、OCC 比较、OCC freespace 评分、三个相关研究分支。本次只给集成建议，未移动 master/分支指针、未合并或运行产品测试。

基线：master=632a794c，当前 HEAD=839be1a3。未 fetch，结论针对本地引用。

## 建议合入顺序

1. **当前主开发线作为首批集成候选**：refactor/packing-call-route-consolidation-20261116，领先 master 291 提交，master 为其祖先，可 fast-forward。15 个 .cache 冻结目录都是其祖先，无需分别合并。src 在最终实测产品 5219d090 与当前 HEAD 间无差异；scripts 仅 README、两项 timing 测试、timing_report 四文件变化，对应已验判官修复 d63ae797。最终报告证明单箱、original3 3/3 通过及三 seed 有界测量完成，不证明物理容量上限或硬件执行合格。
   - 整理当前未提交内容的归属与取舍；不要把未经验证内容混称已验版本。未提交内容本身不随 merge 进入 master，也不必为了合并全部加入。
   - 明确证据落库策略：master→HEAD 共 10395 个文件差异，其中 docs/status/evidence 9451 个文件、约 520 万新增文本行。fast-forward 会接受现有历史；squash 同一棵树也不会自动减少证据文件。保留历史归档和哈希，不能以清理为名删除证据；若要产品与重证据分离，是独立集成决策，不能悄悄重写历史。
   - 在隔离集成目录做源码/安装身份核对及相应离线验证，合并目标字节若未变化，按证据身份复用既有 live，不为了改分支名重跑计分。
2. **研究分支只选一个**：research/uld-curobo-cpu-benchmark-g1 是优先研究集成候选（9 个 master 外提交）。它与 research/uld-upper-layer-curobo-g1 的 research 目录字节完全一致，8 个补丁 patch-id 等价，另加 benchmark 草案文档。原记录有 296 测试通过，但没有 GPU/性能/实机背书；合入当前基线前重新运行相应研究单测并核对外部依赖，不接入生产策略。
3. **硬件 dry-run 修复移植**：agent/eng/dynamic-suction-st3 的唯一提交 5b414cb2 修改 3 文件。旧 suction_pick_session.py 已搬到 pick/，不建议整枝盲 merge。当前 hardware_pick_driver.run 仍先 goto_observe 后处理 dry_run（742–810 附近），旧补丁的禁止运动意图有价值。按当前接口迁移 detect 适配、无运动路径与诊断字段，行为测试证明 goto/运动/真空调用为零。这是源码观察，尚未本轮动态复现；不宣称已修复。
4. **旧评分与比较工具不进首批生产集成**：freespace-s3 可提取历史报告/有用 judge 修复作独立归档或维护改动；occ-compare-g3 有同一 tip 的明确 request_changes，不直接合入。

## 28 个 worktree 明细

| 目录 | 分类 | 建议 |
|---|---|---|
| `elfin_humble_ws` | 当前主开发线内 | 随主开发分支一次集成；冻结目录保留复现 |
| `elfin-capacity-20261125` | 当前主开发线内 | 随主开发分支一次集成；冻结目录保留复现 |
| `elfin-capacity-20261125-g2` | 当前主开发线内 | 随主开发分支一次集成；冻结目录保留复现 |
| `elfin-capacity-attachment-20261126` | 当前主开发线内 | 随主开发分支一次集成；冻结目录保留复现 |
| `elfin-capacity-certreserve-20261126` | 当前主开发线内 | 随主开发分支一次集成；冻结目录保留复现 |
| `elfin-capacity-clock-20261126` | 当前主开发线内 | 随主开发分支一次集成；冻结目录保留复现 |
| `elfin-capacity-precision-20261126` | 当前主开发线内 | 随主开发分支一次集成；冻结目录保留复现 |
| `elfin-capacity-provenance-20261126` | 当前主开发线内 | 随主开发分支一次集成；冻结目录保留复现 |
| `elfin-capacity-recovery-20261126` | 当前主开发线内 | 随主开发分支一次集成；冻结目录保留复现 |
| `elfin-capacity-renderer-20261125` | 当前主开发线内 | 随主开发分支一次集成；冻结目录保留复现 |
| `elfin-entry-ranked-20261125` | 当前主开发线内 | 随主开发分支一次集成；冻结目录保留复现 |
| `elfin-entry-shadows-20261125` | 当前主开发线内 | 随主开发分支一次集成；冻结目录保留复现 |
| `elfin-entry-survey-20261125` | 当前主开发线内 | 随主开发分支一次集成；冻结目录保留复现 |
| `elfin-g12-atlas-binding` | 当前主开发线内 | 随主开发分支一次集成；冻结目录保留复现 |
| `elfin-g12-e0` | 当前主开发线内 | 随主开发分支一次集成；冻结目录保留复现 |
| `elfin-g12-static-sync` | 当前主开发线内 | 随主开发分支一次集成；冻结目录保留复现 |
| `elfin_humble_ws_dyn_st3` | 修复移植候选 | 按新接口迁移唯一 dry-run 修复并行为验证 |
| `elfin_master_b1de4cb` | 已在 master | 无需合并；先保全未提交/ignored 资产再考虑回收目录 |
| `elfin-occ-common-consumer-compat-g1` | 已在 master | 无需合并；先保全未提交/ignored 资产再考虑回收目录 |
| `elfin-occ-compare-g3` | 评审阻断 | 同一 tip 15f56d73 存在判官/发送截止缺陷，暂缓 |
| `elfin-occ-compat-o-control` | 已在 master | 无需合并；先保全未提交/ignored 资产再考虑回收目录 |
| `elfin-occ-freespace-impl-g4` | 历史评分归档候选 | 9 个独有提交含 5 个 benchmark/test 文件及 982 个证据文件；不整枝进产品 |
| `elfin-occ-grid-consumer-compat-g1` | 已在 master | 无需合并；先保全未提交/ignored 资产再考虑回收目录 |
| `elfin-upper-prior-master-g1` | 已在 master | 无需合并；先保全未提交/ignored 资产再考虑回收目录 |
| `elfin_loading_view_acquisition` | patch-id 已合入 | 5fab66ce 等价 master 的 cfd74904；无需重复合并 |
| `elfin_uld_curobo_cpu_benchmark_g1` | 研究集成候选 | 三条研究线择此收敛；新基线研究回归后单独合入 |
| `elfin_uld_upper_layer_curobo_g1` | 研究重复/前代 | 不单独 merge；保全脏改动，与 CPU benchmark 线核对差异 |
| `elfin_uld_upper_layer_g1` | 研究重复/前代 | 不单独 merge；保全脏改动，与 CPU benchmark 线核对差异 |

## 独立分支的证据边界

- occ-compare-g3：master 外 8 提交。2026-11-05 review 对当前 tip 15f56d73 明确 request_changes，包括 B3 发送/截止错误、C7 统计错误、正式判官没有实际调用负控检查。不能用无合并冲突替代质量验收。
- occ-freespace-s3：master 外 9 提交；改动落在 5 个 benchmark/test 文件和 982 个证据文件，并非缺失的核心 observer 实现。正式 L fail、R/O6 not_evaluated 是报告结论，不等于评分工具不能归档；应分别评估工具正确性、当前接口兼容和历史证据保留。此 worktree 有 COMMANDS.sh 未提交修改，需要先保全来源。
- research/uld-upper-layer-g1：6 个独有提交，5 个与 curobo 前代 patch-id 等价；family 调度提交有重写差异，不能只按提交名删掉。原 worktree 1624 条状态（大量文档删除）需独立保全。
- research/uld-upper-layer-curobo-g1：8 个补丁在 CPU benchmark 分支均等价存在，research 树相等；其 RESULTS.md 未提交删除不会被后者自动保留。
- elfin_master_b1de4cb：HEAD 已在 master，但 31 条未提交/未跟踪状态含箱型资产和配置；“已合入”只适用于 HEAD，不代表这些内容已收录。

## Verification

- `git rev-list --left-right --count`、`git merge-base --is-ancestor`：逐 worktree 核查本地 master/HEAD 包含关系。
- `git cherry master codex/s2-view-acquisition`：唯一补丁返回 `-`；master 中定位到 cfd74904。
- `git cherry` 与 `git diff ... -- research`：研究分支补丁关系与研究树同一性核对。
- 读取当前硬件驱动、旧修复 diff、OCC reviews、freespace Result 与研究发布单测记录。
- 尝试 `git merge-tree --write-tree` 预检失败：本机 Git 2.34.1 不支持该选项，exit 128。失败原样保存在 merge_preflight.json；不能宣称已完成冲突预演。后续实际集成需隔离目录处理冲突与验证。
- 未执行新测试、没有修改产品或分支引用；此报告是集成分类，不是新版本验收。

## Pointers

- docs/status/evidence/worktree_inventory/20261126/merge_analysis.json
- docs/status/evidence/worktree_inventory/20261126/merge_preflight.json
- docs/status/evidence/worktree_inventory/20261126/master_diff_summary.json
- docs/status/evidence/capacity_closure/20261125/certreserve_generation/final/REPORT.md
- docs/agents/reviews/2026-11-05_1413_occ-compare-result-review.md
- docs/agents/discuss/2026-11-02_0702_occ-freespace-final-claude.md
- docs/agents/eng/2026-11-14_0843_uld-curobo-cpu-benchmark-draft.md
