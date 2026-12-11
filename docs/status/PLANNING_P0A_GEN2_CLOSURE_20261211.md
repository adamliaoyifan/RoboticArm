# P0-A Gen-2 闭合报告 — 2026-12-11

**Generation 3 补充门禁结论：PASS；`P0A_base_qualified = true`。**

执行冻结补充计划 `7b5dbcc4cbc72565fb33d2dfde5fd49faca7774f`。产品仍为 `a93755853b7717cfdee52a8b052cbd41e736c9cf`，未修改产品源码、未重建安装、未重跑任何 G2-R 单元。Gen-2 原始 BLOCKED 报告、原始失败及所有证据保持原样；本报告是用户授权新一代门禁下的独立结论。

| 门禁 | 结果 | 原始观察 |
|---|---|---|
| G0-R 修订范围 | PASS | 必需产品/验证进程旧记录完整；新记录无主仓 src/install 路径；原 10 个测试辅助进程缺终态作为历史观察保留 |
| G1-R C++ CTest | PASS | `ctest -LE pytest --output-on-failure`：planning 4/4；description 无 C++ 测试、退出 0；两包串行，无 pytest wrapper |
| G1-R 隔离 capture | PASS | 完整 `test_capture_wiring.py` 连续三轮，每轮 10 passed、0 failed、0 skipped；包含 cancel 和 production-rate 两项 |
| G1-R 债务规则 | PASS | 3 条 contact-recess 失败的唯一文件变化为安装态导入 guard，测试名/体安全关键词命中为 0，按冻结补充规则并入 shared debt |
| G2-R 继承 | PASS | 原五组 PASS 原字节继承；本轮重跑次数 0 |
| 裁判 CLI 控制 | PASS | 13 个实际 CLI 正负控制；缺项、错误身份、各门禁失败及违规重跑均正确 BLOCKED |

## 锁定的基线身份

- 产品源码：`a93755853b7717cfdee52a8b052cbd41e736c9cf`。
- 安装：`/tmp/elfin-planning-demand-v2/install-p0a-closed`。
- 闭合 SHA-256：`017708836627b392d0c83d4186b78da95b3a2b3af99003cadec1e776c533bd32`，运行前后完全一致，含冻结辅助原生文件。
- 环境：只 source `/opt/ros/humble/setup.bash` 与闭合安装，`/usr/bin/python3`、CPU 10/11、domain 224、用户 site 禁用；沿用 Gen-2 的明确依赖路径。
- 每次测试前后检查无其他 domain 224 ROS 进程及无并发 CTest/pytest。既存其他任务 `robot_state_publisher` 在 domain 113，已记录、未终止，与本轮 ROS 图隔离。
- 受保护前后账本共 **774,171** 项，SHA/mtime **0 变化**，包含主 src/install、旧安装、Gen-1/Gen-2 与其他历史证据。主仓及 worktree 产品源码 task delta 为 0。
- 最终隔离检查通过，无本任务残留 ROS/测试进程。

## 三轮行为结果

| 轮次 | 通过数 | XML 墙钟 |
|---|---:|---:|
| 1 | 10/10 | 5.556 s |
| 2 | 10/10 | 5.461 s |
| 3 | 10/10 | 5.549 s |

三轮均从已安装 `luggage_planning.capture` 导入。新增路径记录共 30 份，所有四个 C++ 测试二进制有完整起止记录，禁止路径命中为 0。当前三轮全通过，故未触发补充计划规定的旧版本三轮诊断分支。

隔离复验说明两条历史 current-only 失败在本轮条件下没有复现；它支持原有并发干扰解释，但不能单凭三轮通过证明唯一因果或总体可靠性。三轮 AND 是冻结的有限烟测门槛。

## 继承数据与仍存在的债务

| G2-R 单元 | 准备耗时 | 最大搬运倾角 | 本轮处理 |
|---|---:|---:|---|
| inputs03 seed0 | 630.121 s | 78.915° | 原证据继承 |
| inputs03 seed1 | 340.726 s | 93.453° | 原证据继承 |
| inputs03 seed2 | 366.740 s | 163.877° | 原证据继承 |
| A2 seed0 | 219.674 s | 0.219° | 原证据继承 |
| B2 seed0 | 624.919 s | 148.877° | 原证据继承 |

本轮没有重新执行全套 pytest。Gen-2 的 3666 passed / 44 failed / 367 skipped 原样保留；两条 current-only 通过授权隔离复验，另外 42 条 baseline-shared 失败作为债务披露，其中包含按新规则重新分类的 3 条 contact-recess 失败。不得把此结果称为全仓测试全绿。

该资格限定于 P0-A 自碰撞策略和闭合运行基线，不包含小倾角、吸附保持、10 秒规划或十箱完成保证。历史最小工具↔臂杆距离、六段原生 ≤10 ms 采样认证、原始证书 SHA 和 A2/B2 支撑检查继续以 Gen-2 审计为准；未放宽碰撞策略。

## 交付与下一阶段

证据：`/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_p0a_self_collision_repair/20261211/gen3_closure/`，包含 `facts.json`、`verification.json`、`manifest.json`、三轮 XML/log/原始 capture、全部新进程路径、保护账本及裁判控制。Gen-2 证据仅按哈希引用。

用户最新指示覆盖补充计划第 5 节的旧路线：**暂停 Python Line 2 / Line 3 重构**，下一步冻结独立 C++ 联合规划模块 MVP 架构与影子验收；不得据本报告直接接管生产主链。
