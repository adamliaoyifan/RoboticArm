# G12-ATLAS-OFFLINE-REVIEW — 最终报告（操作员授权续跑后完成 D0-D5）

- owner: test/claude/glm-5.3；接持 2026-11-25 09:45；前两轮 blocked 收口后，**操作员明示授权**先验证脚本后续跑（见 OPERATIONS.md 全程留痕，供 test-to-green 审查）
- 受测 `9281eb37…`；bundle `49b03d59…`（10477 文件）digest 独立复算一致
- 解码器调用：合同内 2 次（均死于评测方脚本 bug）+ 操作员授权第 3 次（**rc=0 完整完成**）；合成验证 21/21 在先

## 总判定

| 项 | 结论 |
|---|---|
| 任务执行 | **complete**（第 3 次调用完成 D0-D5；前史见 OPERATIONS.md） |
| D0 身份 | **pass**（digest 复算、identity_gate 前后双 exit0） |
| D1 合格控制 | **pass**（工程全部数值独立复现，见下） |
| D2 全对账 | **pass**（964/964 + 归档 384；零失配） |
| D3 判定/计时 | **pass**（384/384 与 576/576 全 complete NO_VALID_IK、零合法状态、零连接；计时合同零违例） |
| D4 几何 | **pass-with-annotated-discrepancy**（我 118/192 ⊇ 工程 112；6 行系统性中心差 0.2118m，工程方向保守） |
| D5 资源/收口 | **pass**（965/1024、98.877s/300s、216,686,993+298,299=216,985,292B/256MiB、双 native exit0、连接 0/32） |
| 产品 / live | **not_evaluated / not_authorized**（不变；未创建放行件；历史判定原样） |

## D1 — 四控制 + 前代失败对（全部独立解码确认）

| 控制 | native elapsed | 主耗时 | 结果（我解出的） |
|---|---:|---|---|
| 冷首请求 | 0.327843s | **scene_build 0.323209s（98.6%）** | DEADLINE_OR_CHECK_CAP，0 checked states —— 失败保留 |
| 同进程暖正控 | 0.033136s | scene_build 0.026770s | EXACT_TARGET_CHECKED，complete+success，2 checks；**FK 复算位置误差 0.0m、角度 1.26e-16rad** |
| 越限负控 | 0.030491s | — | INVALID_QUERY: seed outside joint bounds，seed=[100]×6 |
| 注入障碍负控 | 0.081846s | ik 0.050397s | NO_VALID_IK，18 checks，diagnostics 含 `g12-control-solid-obstacle` |
| 前代 g1 失败对 | 0.333785s | 无分段（旧版） | DEADLINE_OR_CHECK_CAP —— 原样保留 |

- **冷/暖九字段逐项相等（除 request_id）**：含 scene_cdr 字节、目标、种子、预算。
- 注入对象位置=工具位置（朝向按 runner 构造置单位阵）；我的 at_target 比较含朝向故为 false——构造使然，非差异。
- 六阶段计时全部有限非负；`terminal_stage` 语义（最后进入阶段）与实测一致。

## D2 — 964 对全流式（两遍+第三遍）+ 归档对账

- stored+raw 双 sha256 全对；请求↔响应四元身份全等；(mode,branch,rid) 唯一；模式计数 4+384+576。
- **归档 384 组对账零失配**：目标 <1e-12、种子 ≤1e-12、scene/budget 逐一相等（online 384/384 matching）。
- atlas 臂 rid ⊇ online；**多出的恰 192 行纯种子差异**；共享 384 行目标/场景/预算零改动——无隐藏修改。
- 场景 sha 共 5 个（主场景+注入+分支差异），模型 sha 唯一（`ceb53554…`=g2 运行时一致）。

## D3 — 判定与计时

- online 384/384、atlas 576/576 全部 **complete=true, success=false, reason=NO_VALID_IK**；合法状态 0；连接 0/32（无 *_connection_* 文件）。
- checked_states 13–80（每次有多次检查记录）；native elapsed **0.078979–0.087836s**（工程声明 0.079–0.088 精确吻合）。
- 阶段计时总和 ≤ elapsed+1e-5 **零违例**；terminal_stage：final_validation 963 + seed_prepare 1（越限负控）。

## D4 — 独立 SAT（自带 15 轴实现，未复用 `_intersects`）

- 192 个不同目标中我数出 **118 个载荷×保守体素交叠，且 118 个在 1μm 收缩下仍交叠**。
- 对账（d4_crosscheck.log）：**工程 112 ⊂ 我的 118（eng-only=0）**；6 个仅我方命中的行，载荷中心与工程值差**恒定 0.21179124m**——系统性合成/代表请求选择差异，非 SAT 分歧。
- 结论：工程"112 存在交叠"的声明在我的独立实现下**成立且保守**（真值 ≥112，我测 118）；"其余目标非全臂/路径合法"的限定不变（我方口径 74 个 box-clear）。
- 范围重申：这只是 载荷×保守体素 子集；**不得**推出所有状态 IK 可解、空间不可达或 ULD 已满。

## D5 — 资源与收口

- IK 总计 965/1024；执行+前代 98.877s/300s；本代 native 工件 216,686,993B + 前代 298,299B = **216,985,292B/256MiB**（与工程分毫不差）；双原生子进程 exit0。
- 本审计自身：wall 7.35s、峰值 RSS 165MiB、累计读 2.65GiB/12GiB、输出远低于 64MiB、**零子进程/零 RPC/零仿真**。

## Test-to-green 审查要点（摘要，全文见 OPERATIONS.md）

- 两次合同内失败均为评测方脚本缺陷（numpy 真值 / scipy `.magnitude` 方法），崩溃点均在证据断言之前；
- 第 3 次运行前的全部修改（bug 修复×2、SAT 语义对齐 `>L`、种子阈值 1e-12、增量落盘）**均定稿于看到任何证据值之前**，且断言强度只增不减；
- 合成验证（21/21）在跑证据之前独立抓出会崩掉 D4 的第三个真 bug（box_of 嵌套元组合成）；
- 唯一与工程数值的分歧（118 vs 112）**未做任何拟合**，方向与工程相反于保守侧。

## 建议（≤3，不实施）

1. **（evidence）** 6 个 D4 分歧行的载荷中心 0.2118m 恒定差——工程侧核 `audit_plane_payload.py` 的代表请求选择/位姿合成；不影响本代结论方向。
2. **（hypothesis）** 118/192 的载荷×体素交叠率支持"载箱几何便宜预筛前置"工程方向的优先级。
3. **（evidence）** 冷场景构建 0.323s（98.6% 耗时）vs 暖 0.027s——与上代"首跳整窗持锁"根因一致，工程已修启动路径；若后续 live 仍见首请求慢，此处即解释。

## 工件

`summary.json`（终版，六必需字段）、`pairs_index.jsonl`（964 行增量落盘）、`progress.jsonl`（阶段留痕）、`d4_targets.json`/`d4_full.json`/`d4_crosscheck.log`、`validate_synthetic.{py,log}`、`audit_attempt{1,2,3}.log`、`identity_{pre,post}.log`、`OPERATIONS.md`、`manifest.sha256`。
