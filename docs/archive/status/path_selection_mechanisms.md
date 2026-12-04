# 放置路径的三套机制

日期：2026-10-08。决定：三套都保留，pack 继续用逐段笛卡尔。不把 `TrajectorySelector` 或 `route_producer` 接进当前放置循环，等以后单独优化。

当前 pack（`pack_eval_driver` → `place_smoke_driver` → `PlanMotion`）不调用 `SelectPlacePath`，也不调用 `TrajectorySelector`。

## 1. 逐段笛卡尔 — 现在 pack 用的

代码：`waypoint_generator.py` 造段，`motion_executor.py` 执行。`motion_planner_node` 不选路。

设计目的：对一个已经选定的落点，把进箱、下降、后退分成短段，每段用笛卡尔插值，失败时再交给 MoveIt 的 IK 和碰撞。

设计逻辑：

1. `ComputePlacement` 只交出分数最高的一个落点。
2. 固定段序：`stage_mid`、`stage_late`、`transit`、`traverse`、`insert`、`descend`、`retreat`。返回观察位是之后的 `place_exit`，不在这段列表里。
3. `cartesian` 段先算笛卡尔。比例达到 0.95，且占用扫掠和关节偏移都过，就执行这一条。
4. 比例不够、被占用挡住或偏移被拒时，只有允许 OMPL 的段才改求姿态目标。`insert`、`descend`、`retreat` 默认不允许。
5. 姿态目标先 IK。KDL 失败且 atlas 的 `submit_mode` 含 `joint_goal` 时，再按 FK 核对过的 atlas 种子逐个试。
6. 仍然没有解，这段失败（常见 `error_code=-31`）。不换下一个落点，也不在多条路径之间打分。

验收：`docs/status/evidence/scene_tf_max_boxes/2026-10-08_carryon_release/`。仿真 `scene_tf`，carryon，8 个箱子完成 pick、place、retreat 并回到观察位。第 9 个候选 `(1.58, -0.14, 0.90)` 的 traverse 笛卡尔约 6%，IK `-31`，连续 3 次后驱动停止。规划器没有返回 `BIN_FULL`。

已知缺口：一次只执行最高分落点；笛卡尔折线本身不优化奇异点；手臂碰撞靠这一段上的 MoveIt，不靠事先的路径打分。`RS-27` 仍开着：没有计分实验证明每次 transit/traverse 都走了 selector 路径。

## 2. TrajectorySelector — 几何折线打分

代码：`luggage_planning/trajectory_selector.py`。`SelectPlacePath`（`/trajectory_selector/select_place_path`）是它的服务外壳，节点在 `use_motion` 时随栈启动。算法没有第二份。

设计目的：`ComputePlacement` 给出最多 5 个落点时，为每个落点准备一组携带路径，用占用栅格上的代价选出一对 `(落点, 路径)`，再交给 `PlanMotion`。只替换 `transit` 和 `traverse`。

设计逻辑：

- 每个落点最多 5 条几何折线：direct、clear_top、clear_headroom、corridor、offset。atlas 身份通过时再加格子路径 grid_short、grid_high、grid_clear。
- 碰撞或没有路的行直接不可行，不写成很大的代价。
- 代价越小越好：`C_place` 1.0（落点分倒过来）、`C_dim` 1.0、`C_safe` 1.5、`C_arm` 1.0、`C_eff` 0.5。
- 扫掠看的是载荷相对占用格的间隙，看不见手臂相对箱顶。腕/肘检查只覆盖分数最好的前几条；解不出来就留给 MoveIt。奇异点不是否决条件。
- 几何行可以做笛卡尔探针，比例低于 0.95 则否决，最多探 3 条。格子行不探。

`motion_occ_eval_driver` 的两种入口用的是同一个 `select`：

| | `--selector on`（默认） | `--selector off` |
|---|---|---|
| 调用 | `SelectPlacePath` | 驱动进程内 `TrajectorySelector.select` |
| 笛卡尔探针 | 不传 | 开；探针服务不在则放过 |
| 腕/肘顶空 | 不传 | 前 4 名 `arm_check` |
| atlas 哈希 | 节点配置，默认 `off` | 驱动设为 `strict` |
| 写回 | 服务分别给出 transit 和 traverse | 同一条折线写入这两段 |

验收没有关闭它，也没有证明它可以替换逐段笛卡尔：

- `RS-27` 仍 Open。OCC-1 第 1 次 traverse 笛卡尔比例 0.859，随后 OMPL `FAILURE`，是这条缺陷的原始缺口。
- `/tmp/elfin-st09-g3` 的 `ST09-g5-rehearsal-45`：选出 geometric slot 4，探针通过，随后 `elfin_joint4` 偏移 3.34 rad/m，`PLACE_PLAN_retreat`。
- 同目录 `ST09-g5-rehearsal-46`：五段放下完成，停在 `EXIT_FAILED_STUCK`。`place_exit` 不在 selector 的替换范围内。
- 同目录 `ST09-g5-rehearsal-52` 第二箱：探针 5 条全部比例不够，`PLACE_PROBE_FRACTION_REJECT`，一段动作未执行。
- `2026-09-27` box3：扫掠看不见手臂擦到箱顶。其后加了 `arm_check`，解不出的行仍交给 MoveIt。
- `2026-09-21_1838`：第 0 箱放下段走完，返回观察位时腕关节翻约 π、`j1` 跟踪失败。任务保持 open。

## 3. route_producer — 按边搜索整段路线

代码不在当前 pack 循环里。实现在 `/tmp/elfin-st09-converge-i` 的 `route_producer.py`（`grid_path_search`）。

设计目的：从真实的前沿关节状态逐跳求解整条放置路线（进箱、下降、后退、返回），每跳做 IK 和碰撞，而不是先画一条几何折线再交给 MoveIt。

设计逻辑：

- 每一跳从上一跳的实际关节终点接着解，不用孤立的目标种子。
- 短约束跳（`INSERT`、`DESCEND`）先从前沿做连续局部 IK。同一分支先试，其它肘、腕、朝向分支延后，不删除。
- 目标换分支时，分支切换放在关节空间的 `PORTAL_TRANSIT`。
- 预算：整次请求 10 s，每条边 2 s。同一失败类对同一目标达到 3 次就停止该目标，把时间让给下一个。
- `CERT_BUDGET_S` 是 2 s 的服务时间。认证一次整条路线用 `ValidateRouteV2`。
- atlas 在这里排序和提供种子。`unreachable` 在建路前丢掉。`unknown` 按设计应继续规划，不是末端不可达的证明。`SEARCH_INCOMPLETE` 表示预算或失败上限留下了未试的选择，也不是构型空间无路。

验收：`plan/2026-10-05_st09-i-g3-attribution-plan.md`，held-out 123 个参考可行例。

| 条件 | 通过 | 成功率 | Wilson 下界 |
|---|---|---|---|
| atlas 开 | 112/123 | 0.9106 | 0.8469 |
| atlas 关 | 116/123 | 0.9431 | 0.8872 |
| 基线 | 64/123 | 0.5203 | — |

门槛是成功率不低于 0.95，且下界不低于 0.90。两档都没过。其它门是绿的：slot64 第一段下降比例 1.0，无假成功，无分支翻转，无代理碰撞，无超过 10 s 的运行。剩下的失败是目标已经可行仍 `SEARCH_INCOMPLETE`。atlas 开比关少解 4 例。两条整链 `PLANNING_BUDGET_EXHAUSTED` 当时已经有 IK 目标。G3 实机仿真因此没有排。

`/tmp/elfin-st09-converge-i` 的 `ST09-parallel-I-s6-readiness/5db68f4`：候选文件 470 行，结果 `PLANNING_BUDGET_EXHAUSTED`，探针 0 秒，整次 wall 20.4 秒。459 行原因 `ATLAS_UNKNOWN_STRICT`，`route_build_count` 为 0，建路前就丢掉了。其中 341 行两个朝向的查询都是 status 0。`ATTEMPT_SUMMARY` 写明实际试过 10 个槽，全是 reachable（639、656、638、655、637、636、654、653、635、652）；另外 299 个已有种子的槽没轮到。时间花在这 10 次 reachable 建路上。文件按 `placement_score` 从高到低排列，两个 1.3 的 unknown 出现在最前面，那是请求列表的顺序。这不是容器里每一个几何可放置点都是 unknown。

`placement_corridor_supergraph_g1` 的几何上清探针没有跑 `ValidateRouteV2`，结论 `not_earned`。slot 656 的认证探针在 2 s 内报不出接触；30 s 诊断预算下各段有效，而那次 30 s 不算通过。

## 保留

三套都留在仓库里。pack 只走第 1 套。第 2 套的折线不能当作已避开奇异点和手臂碰撞的轨迹。第 3 套在验收过门之前不接入 pack。以后若改选路，单独开一项，并保留上述证据里的失败形态：unknown 被整行丢掉、笛卡尔比例探针不再试关节目标、retreat 关节偏移、返回观察位、以及有解的目标因预算停在 `SEARCH_INCOMPLETE`。
