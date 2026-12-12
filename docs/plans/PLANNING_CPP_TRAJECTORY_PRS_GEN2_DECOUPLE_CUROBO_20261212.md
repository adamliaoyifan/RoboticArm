# Generation 2 增补：解耦 cuRobo、疏通传统 C++ 主线（T00–T05 优先）

- role: reviews · agent: antigravity · status: dispatch_ready
- date: 2026-12-12
- owner: `codex/gpt-6-astra` (Astra high, direct handoff — no `OPEN.md` row)
- lineage: supersedes **only** the cuRobo coupling clauses (§1 G01/G02 coupling, §3.1.4 mandatory cuRobo S3 checks, §4 `T00`/`T02` GPU gates) of `PLANNING_CPP_TRAJECTORY_PRS_20261212.md` (`5abec8c6`, generation 1) per user ruling `2026-12-12` ("同意 curobo 解耦").
- base revision: `5abec8c6` on `feat/cpp-dual-motion-20261212` in `/tmp/elfin-cpp-dual-motion-20261212`
- inputs referenced:
  - `docs/status/PLANNING_PROGRESS_EVIDENCE_REVIEW_20261212.md` (118-case verified evidence review)
  - `T00` candidate `7c5f97b9` / `9fdd3b2f` (`/tmp/elfin-traj-T00-candidate`)
  - `T01` candidate `07302460` / `3a778d9e` (`/tmp/elfin-traj-T01-candidate`, already `PASS_WITH_OPERATOR_RULING`)

## 1. 裁决背景与不变底线

实测证据（[PLANNING_PROGRESS_EVIDENCE_REVIEW_20261212.md](file:///home/adamliao/work/elfin_humble_ws/docs/status/PLANNING_PROGRESS_EVIDENCE_REVIEW_20261212.md) §4）表明：
- **传统 C++ 候选**在 S3 关探针测试中已实现 **15/15 获证**（`inputs03 3.617 s` 5/5 ≤5 s、`A2 5.288 s`、`B2 5.354 s`），且 `distanceSelf` 占在线检查 **92.7%–93.3%**（`1.85–3.40 s`），是跨过 5 秒线的第一杠杆。
- **cuRobo GPU 候选**（RTX 5090）在同组仅 **3/15 获证**（`inputs03 3/5 5.697 s`，`A2 0/5`，`B2 0/5`，36 次 `-9` 强杀），且绑定在 `T00` 准入门上导致 `T01` 无法合入、`T02–T18` 全线冻结。

**以下安全与质量底线完全不变（零放宽）：**
1. `P0A_base`（`a9375585`、`install-p0a-closed` SHA `017708836627b392d0c83d4186b78da95b3a2b3af99003cadec1e776c533bd32`）与历史 2.01 m 归档几何只读保护不变。
2. 24 对可动工具↔臂杆 ACM fail-closed、在线下界 `≥2 mm`、独立逐点原始有符号最小距离 `≥0 m`、载箱连续区间倾角上界 `≤10°`、六段原生 `≤10 ms` 认证与 `SHA256(raw_request + raw_response)` 不变。
3. 单请求绝对硬上限 `≤10.0 s`、目标 `≤5.0 s`、认证预留 `4.305961 s` + 响应预留 `0.05 s`、`CPU 10/11`、`domain 224`、`Atlas OFF`、零主仓 `src/`/`install/` 读写不变。
4. `T03 → T04 → T05` 必须逐对精确对照 FCL、证明保守下界永不高估后才可在线启用，严禁未经证明跳过检查。

## 2. cuRobo 解耦规则（Generation 2 修订）

1. **主线与 GPU 彻底分轨**：
   - 主线序列：`T00-trad → T02-trad（集成已核准 T01） → T03 → T04 → T05 → [T05 后非计分摸底评审点] → T08..T17 → T18`。
   - 上述所有主线 PR 的 `Live`、`Perf` 与合入门禁**仅运行并裁决 `--motion-backend traditional`**（及原无开关默认入口一致性）。
   - 取消 Generation 1 §3.1.4 中要求 `T02、T05、T07、T08、T10、T11、S01、T13、T14、T16、T17` 同步运行 cuRobo S3 的阻塞门禁。
   - `G01`（GPU 传输优化）与 `G02`（双端复核）降为**独立旁支**，不再阻塞任何传统端 PR 合入或 `T18` 传统端封版。
2. **代码隔离保留**：
   - 不删除现有 `curobo_bridge.py` 或双端参数接口，但新增/保留安装态导入隔离控制：运行默认入口或 `--motion-backend traditional` 时，**进程严禁导入 cuRobo、严禁访问 miniconda Python、严禁拉起任何 GPU 子进程**。

## 3. 近期逐项门禁与交付顺序（第一波：`T00-trad → T02-trad → T03 → T04 → T05`）

### 3.1 `T00-trad`：修复统计缺陷 + 传统端干净闭合（基于 `5abec8c6` + 吸收 `9fdd3b2f` 有效修复）
- **必修缺陷（来自 T00 attempt02 审查）**：
  1. 缺失核心汇总（`None`）不得计作一种合法 binding 类别，须与真实绑定分歧分开列账。
  2. 拆分 `gpu_no_success` 混标字段，确保非 GPU 失败绝不落入 GPU 计数桶。
  3. 明确分离“确定性离/在线探针开销控制”与“在线规划可靠性”账本。
- **Unit**：保留 `T00` 全部时钟/丢包/错绑/早退控制 + 缺失摘要与隔离控制（traditional 路径零 GPU/conda 导入与进程），0 失败、0 跳过。
- **Live & Perf（仅传统端，禁止 GPU 进程并存）**：
  - 安装态复算传统历史 3 份收据精确 3/3。
  - S3（`inputs03 / A2 / B2`）传统端关探针 5 对交替（先父后候）+ 各开探针 1 次闭合归因（互斥误差 `≤1e-6 s`）。
  - 放行条件：**候选侧 15/15 获证（`inputs03 5/5`, `A2 5/5`, `B2 5/5`）**、0 缺失核心汇总、0 异常退出（`-9`）、每场景候选获证数 `≥` 父版、所有双侧 5/5 场景关探针中位开销 `≤3%`。若父版 `A2` 在优化前仍因贴近 5.644 s 搜索线偶发 4/5 而候选为 5/5，如实记录为 `parent_pre_t05_jitter_observed` 并保留原始证据（不阻断纯计时 PR）；候选侧任一单元失败立即 **BLOCKED**。
- 交付：`docs/status/PLANNING_CPP_TRAJECTORY_T00_TRAD_20261212.md`、`ledger.json`、`verification.json`、`manifest.json`。通过后合入 `feat/cpp-dual-motion-20261212`。

### 3.2 `T01`（沿用已核准结果）+ `T02-trad`：将 `D14` 集成到共享传统入口
- `T01`（`07302460`，`PASS_WITH_OPERATOR_RULING`）不重跑；将其有效隔离代码合入 `T02-trad`。
- 同步补齐 `T01` 报告遗留的**接触提案阶段超时证据缺口**（若在进入核心决策前于接触提案阶段触发截止，必须写出结构化失败清单与耗时账本，并增补行为控制）。
- **Unit**：14 份输入身份与篡改拒绝控制 + 接触提案超时负例 + traditional/默认路径零 GPU/conda 隔离控制。
- **Live & Perf（仅传统端）**：
  - 无开关与显式 `--motion-backend traditional` 在 S3 上均满足门禁 `R`（各 5 对）；
  - 显式传统端跑 `D14` 各一次，保留 `T01` 原 `12/14` 获证集，`14/14` 有完整收据且各 `≤10 s`，冻结传统端 `D4`（`A01, A10, B01, B05`）起点；不跑 GPU `D14`。
- **操作者/reviews 复核点**：`T02-trad` 证据复核通过后再合入并开 `T03`。

### 3.3 `T03 → T04 → T05`：打掉 `distanceSelf` 93% 耗时（核心 5 秒突破波）
- **完全继承 Generation 1 §2.3 与 §4 `T03`/`T04`/`T05` 的全部安全、逐对覆盖、144 档单元控制、22,472 点 `T3` 零差异与历史 91 步第 67 步底座碰撞拒绝要求**；仅按本增补第 2 节**去除 `T05` 中的 cuRobo S3 检查**。
- **`T05` 目标门禁（传统端）**：
  - `S3` 与 `D4` 满足 `R`；`D14` 逐箱复核不丢失原 12 个获证样本；
  - `A2`、`B2` 在线检查中位数各降 `≥15%`（设计目标 `≥25%`），各自端到端中位数变快，且逐例报告 `≤5 s` 比例（含 P95）；
  - 精确调用次数 + 保守证明跳过次数 == 待测总次数，独立 FCL 24 对 raw signed min `≥0 m` 零退步。
- **操作者/reviews 复核点（`T05` 完成后强制停机评审）**：
  - `T05` 通过并把 S3 压进 `< 5 s` 后，在进入 `T08–T13` 前先汇报 `T05` 实测数据，由操作者决定是否先插一次轻量非计分摸底（`D14 B02/B05` 失败归因 + 1 轮 `V2/W2` 五箱十箱试跑）再裁剪 `T08–T13`。

## 4. 隔离与证据路径

- 主线分支：`feat/cpp-dual-motion-20261212`（`/tmp/elfin-cpp-dual-motion-20261212`），各 PR 仍按独立 parent/candidate worktree 实施，避免交叉污染。
- 证据路径沿用 `/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/<PR_ID>/attempt<NN>/`（使用新 PR 标签 `T00_trad`、`T02_trad`、`T03`、`T04`、`T05`，绝不覆盖历史 `T00`/`T01` 证据）。
- 每次验收仍须保留完整 `identity`、`paired_metrics`、`verification`、`manifest`、前后保护树清单与 0 残留进程收据。
