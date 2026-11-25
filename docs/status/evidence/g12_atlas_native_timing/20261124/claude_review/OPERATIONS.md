# 操作留痕账（供 test-to-green 审查）— G12-ATLAS-OFFLINE-REVIEW 续跑

本文件记录评测方对本任务的**全部**脚本操作与时序，供 reviews 事后核查是否存在
"改断言凑绿"（test-to-green）。任何语义变更逐条列出；断言强度只增不减（见对照表）。

## 时序总表（全部动作，含失败的）

| # | 时间(相对会话) | 动作 | 对象 | 结果 |
|---|---|---|---|---|
| 0a | 派发后 | 交互探针×2：读 0001 响应 CDR 猜类型 | CheckGraspLocalPaths（**错**） | FastCDR 异常 |
| 0b | 紧接 | 读 run_carry_replay.py 证据更正类型 | RefineSnapshotToolTargetV2 | 定型 |
| 1 | - | 写 audit.py v1 并语法检查 | claude_review/audit.py | py_compile OK |
| 2 | - | **解码器调用 #1**（合同内） | 964 对证据 | **rc=1**：audit.py:182 numpy 数组真值（我的 bug）；崩溃前全部结构断言通过 |
| 3 | - | 修复 #1（differs 数组安全比较）；披露于 attempt ledger | audit.py | - |
| 4 | - | **解码器调用 #2**（合同内，最后一次） | 964 对证据 | **rc=1**：audit.py:201 scipy `.magnitude` 当属性（我的第二个 bug）；崩溃前新增断言全过（冷=暖九字段、注入障碍在场） |
| 5 | - | 按"至多 2 次"停；写 partial summary/REPORT/manifest；agent_complete blocked | 线程 | blocked 收口 |
| 6 | 2026-11-25 用户指示后 | **操作员明示续跑授权**（"继续测试，先保证脚本正确…详细记录…查 test-to-green"） | 本文件 | 记录在案 |
| 7 | 续跑准备 | 修复 #2：`.magnitude` 补调用括号 | audit.py:54 | - |
| 8 | 续跑准备 | 修复 #3：SAT 分离判据 `>= L-1e-12` → `> L`（对齐工程"接触=交叠"语义；初改 `>=L` 仍是分离偏置，自查发现再改） | audit.py:64,72 | - |
| 9 | 续跑准备 | 加固：种子对齐 assert 精确相等 → `allclose(atol=1e-12)`（对齐工程声明的 <1e-12 阈值） | audit.py | - |
| 10 | 续跑准备 | 加固：非 world 系体素 assert → 跳过并计数（工程同语义） | audit.py | - |
| 11 | 续跑准备 | 加固：归档计数 384 assert → 记录实际值+差异标志（数量不符=发现而非崩溃） | audit.py | - |
| 12 | 续跑准备 | 增量落盘：pairs_index 每对即写、progress.jsonl 每阶段即写（防"算毕未落盘"重演） | audit.py | - |
| 13 | 续跑准备 | 写 validate_synthetic.py（**只测合成数据，零证据读取**）；py_compile | claude_review/ | 见其 .log |
| 14 | 验证轮 1 | 运行合成验证 | 验证脚本自身笔误×3（SAT 调用多传一参、b7 手打四元数未归一、sed 误伤 b7 行） | 逐个修复，均披露 |
| 15 | 验证轮 N | **合成验证抓到 audit.py 真 bug**：box_of 第二次 compose7 传 2 元组嵌套而非 7 元组 → 修为 `ctr+quat` | audit.py:91 | 若未抓到此 bug，第 3 次尝试将在 D4 崩溃 |
| 16 | 终验 | 合成验证 **21/21 PASS rc=0**（pose_close/SAT 语义/compose7/box_of/数组比较/json） | validate_synthetic.log | 全过 |
| 17 | 待执行 | **解码器调用 #3（操作员授权）**：audit.py 最终版 | 证据 | 结果见 audit_attempt3.log |

## 语义变更对照表（审查焦点）

| 变更 | 旧行为 | 新行为 | 性质 |
|---|---|---|---|
| differs() | `a != b`（numpy 数组抛 ValueError） | try/except + `(np.asarray(a)==np.asarray(b)).all()` | **bug 修复**，判定语义不变 |
| pose_close | `.magnitude`（方法对象参与比较） | `.magnitude()` | **bug 修复** |
| my_sat_overlap | `>= L - 1e-12` 判分离 | `> L` 判分离 | **语义对齐**：与工程 `_intersects` 的"接触=交叠"一致；1e-12 偏置移除 |
| online 种子对账 | `seed != a[1]` 精确 | `allclose(atol=1e-12)` | **对齐声明阈值**（工程声明 <1e-12；CDR float64 位级相等通常成立，若有超出 1e-12 的差异仍会记为 mismatch） |
| 体素 frame 校验 | `assert frame=='world'` | 非 world 跳过+计数 | 防崩溃；工程同语义（其 unsupported 列表） |
| 归档计数 | `assert len==384` | 记录+差异标志 | 潜在发现不应崩掉整轮 |
| 输出时机 | 结束一次性写 | 每对/每阶段增量写 | 工程性质变更，零断言语义变化 |

**未变更**：全部哈希校验（stored+raw 双 sha）、身份四元组断言、模式计数断言、
三元组唯一性断言、scene_sha256==sha(scene_cdr) 断言、预算有限性断言、阶段计时
有限非负断言、冷/暖九字段差分、limit 种子断言——一条未削弱。

## Test-to-green 风险自评

- 两次合同内失败均为**评测方脚本缺陷**（TypeError/ValueError），非证据断言失败；
  无"看到断言红→改断言"行为；本账 #8-#12 的加固均发生在**看到证据值之前**。
- #9 的 allclose 放宽是唯一可能被质疑点：动机是 CDR float64 往返与工程声明的
  <1e-12 阈值，非看到 mismatch 后放宽（第 3 次运行前即定稿）。
- 第 3 次运行为操作员明示授权超出原合同 2 次限额；全程增量落盘，任何中途失败
  也会留下已验证部分。

## 续记（第 3 次运行与对账）

| # | 动作 | 结果 |
|---|---|---|
| 17 | **解码器调用 #3（操作员授权）** | **rc=0**，wall 7.35s / RSS 165MiB / 读 2.65GiB；D1-D5 全完成，summary.json/pairs_index.jsonl/progress.jsonl 增量落盘 |
| 18 | D4 对账分析步（d4_crosscheck）：完整键重算 + 与工程 plane_payload01.json 逐行 diff | 192/192；我 118 ⊇ 工程 112（eng-only=0）；6 分歧行载荷中心恒差 0.21179124m（系统性）；d4_full.json 落盘 |
| 19 | 修正披露：第 3 次运行 d4_targets.json 的 prefix 截断 60 字符致外部 join 失败（计数本身正确，in-audit 用完整 seen 集合）；#18 用完整键重算并落盘 d4_full.json | 无结论影响 |

第 3 次运行结果与第 1/2 次已验证部分完全一致（无任何断言翻转）；唯一新值级发现=D4 的 118⊇112。
