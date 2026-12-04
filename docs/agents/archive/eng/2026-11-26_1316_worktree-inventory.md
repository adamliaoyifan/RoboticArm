# 2026-11-26 -- Worktree 与分支整理

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

本次清理 7 个已不存在目录的 worktree 登记，35 → 28；95 个分支指针、28 个现存工作目录及其工作树状态均保持原样。未删除真实目录、分支、构建安装产物或验收证据。

## 当前主线

- 当前分支：`refactor/packing-call-route-consolidation-20261116`，HEAD `839be1a3`。
- 本地 `master`：`632a794c`；master 是当前 HEAD 的祖先，当前分支领先 291 个提交、落后 0。此次未 fetch，远端信息只代表本地缓存。
- 容量最终产品：`5219d090`；计时判官：`d63ae797`；两者已在当前分支历史内。冻结产品目录仍保留。
- 95 个本地分支中，41 个 tip 是当前 HEAD 的祖先（含当前分支），40 个是 master 的祖先。其余 54 个不是当前 HEAD 的祖先；这不证明补丁未被 cherry-pick，不能据此直接合并或删除。

## 分类与处理

| 分类 | 数量 | 处理 |
|---|---:|---|
| 主工作区 | 1 | 保留；先按归属整理未提交内容，再安排集成 |
| .cache 冻结测试目录 | 15 | 全部 HEAD 已包含于当前分支；保留 install/构建/路径绑定 |
| 其他现存工作区 | 12 | 研究、旧基线、独立任务分别保留 |
| 失效登记 | 7 | 已 prune，仅移除 Git 元数据 |

## 现存 worktree 明细

“改动条目”采用 git status 默认目录折叠统计，不等于文件精确数量；不含 ignored 文件。干净状态不代表没有构建、安装或证据资产。

| 路径 | 分支 / detached HEAD | 改动条目 | tip 已含于当前分支 |
|---|---|---:|---|
| `/home/adamliao/work/elfin_humble_ws` | `refactor/packing-call-route-consolidation-20261116` | 52 | 是 |
| `/home/adamliao/.cache/elfin-capacity-20261125` | `detached c77576f1` | 0 | 是 |
| `/home/adamliao/.cache/elfin-capacity-20261125-g2` | `detached 55b1f13f` | 0 | 是 |
| `/home/adamliao/.cache/elfin-capacity-attachment-20261126` | `detached 2d8f88d4` | 0 | 是 |
| `/home/adamliao/.cache/elfin-capacity-certreserve-20261126` | `detached 5219d090` | 0 | 是 |
| `/home/adamliao/.cache/elfin-capacity-clock-20261126` | `detached a630ee19` | 0 | 是 |
| `/home/adamliao/.cache/elfin-capacity-precision-20261126` | `detached eb1ba6e2` | 0 | 是 |
| `/home/adamliao/.cache/elfin-capacity-provenance-20261126` | `detached fa4842c9` | 0 | 是 |
| `/home/adamliao/.cache/elfin-capacity-recovery-20261126` | `detached 0015e996` | 0 | 是 |
| `/home/adamliao/.cache/elfin-capacity-renderer-20261125` | `detached a5ab38d1` | 0 | 是 |
| `/home/adamliao/.cache/elfin-entry-ranked-20261125` | `detached 3a4d9cec` | 0 | 是 |
| `/home/adamliao/.cache/elfin-entry-shadows-20261125` | `detached ff7d910e` | 0 | 是 |
| `/home/adamliao/.cache/elfin-entry-survey-20261125` | `detached 27f53afd` | 0 | 是 |
| `/home/adamliao/.cache/elfin-g12-atlas-binding` | `detached 9281eb37` | 9 | 是 |
| `/home/adamliao/.cache/elfin-g12-e0` | `detached cc41a2e8` | 2 | 是 |
| `/home/adamliao/.cache/elfin-g12-static-sync` | `detached 347f0f9b` | 2 | 是 |
| `/home/adamliao/work/elfin_humble_ws_dyn_st3` | `agent/eng/dynamic-suction-st3` | 0 | 否 |
| `/home/adamliao/work/elfin_master_b1de4cb` | `detached b1de4cb9` | 31 | 是 |
| `/tmp/elfin-occ-common-consumer-compat-g1` | `agent/eng/occ-grid-compat-g2` | 0 | 是 |
| `/tmp/elfin-occ-compare-g3` | `agent/eng/occ-compare-g3` | 0 | 否 |
| `/tmp/elfin-occ-compat-o-control` | `detached cbdd5364` | 0 | 是 |
| `/tmp/elfin-occ-freespace-impl-g4` | `agent/eng/occ-freespace-s3` | 1 | 否 |
| `/tmp/elfin-occ-grid-consumer-compat-g1` | `agent/eng/occ-grid-consumer-compat-g1` | 0 | 是 |
| `/tmp/elfin-upper-prior-master-g1` | `integration/upper-prior-master-g1` | 0 | 是 |
| `/tmp/elfin_loading_view_acquisition` | `codex/s2-view-acquisition` | 2 | 否 |
| `/tmp/elfin_uld_curobo_cpu_benchmark_g1` | `research/uld-curobo-cpu-benchmark-g1` | 0 | 否 |
| `/tmp/elfin_uld_upper_layer_curobo_g1` | `research/uld-upper-layer-curobo-g1` | 1 | 否 |
| `/tmp/elfin_uld_upper_layer_g1` | `research/uld-upper-layer-g1` | 1624 | 否 |

## 未提交内容处理顺序

1. 主工作区原有 52 条状态：33 条 tracked 修改、19 条未跟踪条目（目录折叠口径）。主要是协调/评审/证据记录，另含规则、忽略配置、工具和未跟踪测试。逐组核对后提交，不能一并当成已验收产品。
2. `elfin_master_b1de4cb` 有 31 条状态，包括箱型模型、launch、配置及已暂存资产，必须保留并追溯基线 overlay 归属。
3. `elfin_uld_upper_layer_g1` 有 1624 条状态，大量文档删除；`elfin_uld_upper_layer_curobo_g1` 有 RESULTS.md 删除。未确认意图前不 restore、不 clean、不删除目录。
4. 三个 g12 冻结目录的未跟踪项全为 COLCON_IGNORE；它们影响包发现，不能当作无用临时文件清掉。
5. 其余脏工作区有历史证据脚本修改或未跟踪 build/install 目录，按原任务归档。

## 后续整理方向

- 开发继续使用当前主分支；最新容量冻结目录只用于复现，不在其中继续开发。
- 下一步先处理主工作区未提交内容，再审查当前分支合入 master；本次没有自动合并这 291 个提交。
- 如需回收磁盘，先检查历史冻结目录的 ignored 资产、证据路径引用及进程占用，再按代次归档/删除；此次未做磁盘回收。
- 无 worktree 且已合入的旧任务分支可作为下一批归档候选；保留名字到提交的清单后再处理。

## 分支完整分类

### tip 已包含于当前分支

- `agent/eng/grid-1cm-g1` → `e6a5b19f`
- `agent/eng/integration-prior-g1` → `b33dda91`
- `agent/eng/master-pack-baseline-g1` → `e3a1968c`
- `agent/eng/master-pack-baseline-g2` → `56b2a41f`
- `agent/eng/master-pack-baseline-g3` → `ce361117`
- `agent/eng/occ-block-incremental-g4a-g2` → `8a372dee`
- `agent/eng/occ-boundary-repair-g4a-g3` → `0da4086b`
- `agent/eng/occ-common-consumer-compat-g1` → `26f59db3`
- `agent/eng/occ-crop-g1` → `fd8f57a1`
- `agent/eng/occ-freespace-impl-g2` → `1181a52e`
- `agent/eng/occ-freespace-impl-g3` → `08c5e57b`
- `agent/eng/occ-fusion-vect` → `15b36cf7`
- `agent/eng/occ-grid-acceptance-g6` → `6f5dd8ec`
- `agent/eng/occ-grid-compat-g2` → `2d20d388`
- `agent/eng/occ-grid-consumer-compat-g1` → `7a542ebf`
- `agent/eng/occ-query-index-g2` → `3621419c`
- `agent/eng/occ-query-index-g3-claude` → `7863a840`
- `agent/eng/occ-query-isolated-g4-a` → `7e0cf062`
- `agent/eng/occ-query-opt` → `a34472d0`
- `agent/eng/occ-reader-serving-split` → `6f759022`
- `agent/eng/occ-summary-wire-fix-g1` → `525abcb8`
- `agent/eng/octomap-repair-2cm-g1` → `a70929be`
- `agent/eng/octomap-repair-2cm-s2g10` → `2ec23931`
- `agent/eng/octomap-repair-2cm-s2g6` → `4fcd35c6`
- `agent/eng/octomap-repair-2cm-s2g7` → `5643039b`
- `agent/eng/octomap-repair-2cm-s2g8` → `03334c0b`
- `agent/eng/octomap-repair-2cm-s2g9` → `702ed36e`
- `agent/eng/placement-hull-g3` → `777924a1`
- `agent/eng/placement-prior-g1` → `f3209f3f`
- `agent/eng/placement-structural-core` → `7a285eb4`
- `agent/eng/return-observe-precommit` → `20d5206e`
- `agent/reviews/occ-query-g3-handoff-plan` → `26339903`
- `agent/reviews/occ-query-g4-dispatch-plan` → `1c0049d4`
- `agent/reviews/occ-query-index-g1-plan` → `c15d002d`
- `agent/reviews/occ-query-index-g2-plan` → `b9f4b2dc`
- `agent/reviews/placement-structural-g3-plan` → `e90bddb7`
- `agent/test/occ-octomap-cursor-g1` → `d3cb53ea`
- `agent/test/occ-octomap-perf-measure-g1` → `57d8c0bf`
- `integration/upper-prior-master-g1` → `6bf14c53`
- `master` → `632a794c`
- `refactor/packing-call-route-consolidation-20261116` → `839be1a3`

### tip 尚非当前分支祖先（需独立核对补丁与任务状态）

- `agent/eng/bounded-cartesian-g1` → `223d3a7a`
- `agent/eng/dynamic-suction-st3` → `5b414cb2`
- `agent/eng/lrf-p1` → `097cd8e1`
- `agent/eng/occ-compare-g3` → `15f56d73`
- `agent/eng/occ-e2e-eval-cursor-g4` → `645d3d0c`
- `agent/eng/occ-freespace-impl-g1` → `eb6f5a1b`
- `agent/eng/occ-freespace-impl-g4` → `75ec78fa`
- `agent/eng/occ-freespace-s3` → `90049efe`
- `agent/eng/occ-g4b-gen3` → `eefb4822`
- `agent/eng/occ-octomap-observer-g1` → `a0121527`
- `agent/eng/occ-octomap-perf-g1` → `545090eb`
- `agent/eng/occ-reset-validity-impl` → `9cc59da1`
- `agent/eng/occ-structure-optimize` → `18fa18ce`
- `agent/eng/placement-cost-g2` → `5135ba7f`
- `agent/eng/placement-regions` → `b6734be7`
- `agent/eng/placement-regions-integration` → `17a01233`
- `agent/eng/placement-s1-freeze` → `647b39d4`
- `agent/eng/sim-r1-2-g1` → `3dca6f9e`
- `agent/eng/sim-r1-5-g1` → `2df9d09d`
- `agent/eng/st-1-status-report` → `8eedebd6`
- `agent/eng/st09-n3-recovery-20261015` → `f912831c`
- `agent/eng/tcig-2-g2` → `a7df9f95`
- `agent/eng/tcig-4` → `10a93e89`
- `agent/eng/tcig-5` → `7a8bff1a`
- `agent/eng/tcig-7-atlas-g1` → `c499e818`
- `agent/reviews/occ-boundary-repair-plan-g3` → `d87c5731`
- `agent/reviews/occ-dual-backend-plan` → `d7af0b70`
- `agent/reviews/pfr7-g4-plan` → `b339cf9a`
- `agent/reviews/placement-cost-dispatch-g2` → `b976fe53`
- `agent/test/pfr7-g10` → `ac66e28b`
- `agent/test/pfr7-g6` → `d0896360`
- `agent/test/pfr7-g7` → `59b5060c`
- `agent/test/pfr7-g8` → `85168758`
- `agent/test/pfr7-g9` → `3b0189e2`
- `archive/rescue-frame-st09-dirty-20261013` → `c1c77560`
- `archive/rescue-st09-g3-dirty-20261013` → `0a5587bb`
- `archive/rescue-st09-i-tools-20261013` → `f912831c`
- `backup/g3-fix-pre-split` → `01b44e1d`
- `codex/post-place-confirmation` → `11812d24`
- `codex/s2-view-acquisition` → `5fab66ce`
- `experiment/st09-qp-preserved` → `555dbc5d`
- `integration/ros2-humble-20260910` → `a3e767e8`
- `integration/ros2-humble-archive-final` → `bcdbe100`
- `integration/ros2-humble-monorepo-20260910` → `d5a28c6d`
- `placement_planner` → `bc5f3d38`
- `plans/status-report-regen-20260911` → `6b9709f5`
- `research/uld-curobo-cpu-benchmark-g1` → `1482dc93`
- `research/uld-upper-layer-curobo-g1` → `d4c88854`
- `research/uld-upper-layer-g1` → `5d0d31d7`
- `ros2_humble` → `48e034b8`
- `ros2_humble-on-master` → `50a7b500`
- `ros2_jazzy` → `cc8cefb1`
- `wip/agent-dirty-20260910` → `b04f9989`
- `wip/main-placement-premerge` → `acf399f7`

## Verification

- `git worktree prune --dry-run --verbose --expire now`：预览恰 7 个目录不存在的登记。
- `git worktree prune --verbose --expire now`：删除同一组 7 条登记。
- 复核：95 个分支 SHA 不变；28 个目录仍在，状态与整理前一致；当前 HEAD 不变。
- 产品测试未运行：仅清理失效 Git 登记、生成清单，没有产品修改。

## Pointers

- `docs/status/evidence/worktree_inventory/20261126/before.json`
- `docs/status/evidence/worktree_inventory/20261126/after.txt`
- `docs/status/evidence/worktree_inventory/20261126/verification.json`
- `docs/status/evidence/capacity_closure/20261125/CERTRESERVE_FINAL_BINDING.json`
