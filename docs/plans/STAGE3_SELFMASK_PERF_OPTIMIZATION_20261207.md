# Stage 3 Self-Mask Performance Optimization & ST-3D Gen 2 Plan (2026-12-07)

- parent: `LIDAR-STAGE3-20261207`
- base_plan: `docs/plans/STAGE3_LIDAR_CPP_FRONTEND_AND_UNIFIED_LAUNCH_20261207.md` (`ca8c67aa`)
- base_revision: `31113ac57076cae43edfee3500a0a04e741e0d16`
- author: `reviews / cursor-planner-reviewer / gemini-4-neon`

---

## 1. 实测瓶颈定位（Measurement Before Inference）

在 `ST-3D` gen 1（`obs_lidar_cpp_v2_01` / `obs_lidar_cpp_v2_02`）中，`obs_lidar_cpp_v2_02` 同分卷端到端 p90 达到 `54 ms`（门槛 `<= 50 ms`）。直接对实跑录包逐帧关联 `/livox/lidar -> /luggage/observation/lidar_points` 跳变耗时，并在真实 `robot.urdf` + `/opt/ros/humble/lib/libgeometric_shapes.so` 上实测，定位到单一精确根因：

1. **实包逐帧耗时与 `robot_removed` 严格线性正相关**（`tf_wait_ms = 0.0005 ms`）：
   - `robot_removed < 1000`：`self_mask` 跳 p50 = `5.0 ms`
   - `1000 <= robot_removed < 1500`：p50 = `34.0 ms`（p90 = `42.9 ms`）
   - `1500 <= robot_removed < 2000`：p50 = `46–51 ms`（max = `63 ms`）
   - `robot_removed >= 2000`：p50 = `62.0 ms`（max = `68.0 ms`，约 **30 µs / 命中点**）
2. **源码与反汇编机制**（实测 `obs_lidar_cpp_v2_02/runtime/robot.urdf` 15 个碰撞体）：
   - ROS Humble `libgeometric_shapes.so` 的 `bodies::ConvexMesh::isPointInsidePlanes()` 在**每个点、每个平面**的内层循环里执行一次 `std::map<unsigned int, unsigned int>` 红黑树查找以获取对应三角形顶点，并重复点乘。
   - 机械臂各连杆凸包平面数：`elfin_link3` **2,598 面**（`r=0.458 m`，`aabb=0.837×0.150×0.182 m`，距 `livox_frame` 仅 `0.181 m`，2,000 次命中耗时 **42.6–49.7 ms**）、`elfin_link4/5` 各 **2,088 面**（~29 ms）、`elfin_link2` **1,271 面**（17.2 ms，`r=0.534 m` 球体积是 AABB 的 15.7×）、`elfin_base` **1,024 面**（13.8 ms）、`elfin_link6` **841 面**（11.2 ms）、`elfin_link1` **658 面**（8.9 ms）。
   - 相反，离雷达最近的末端体极轻：`mid360_mount_frame` / `camera_link`（BOX 原语，`0.0038 ms`/2,000 点）、`suction_panel[0..4]`（6–64 面，`0.09–0.85 ms`）、`eef_mount_adapter`（146 面，`1.96 ms`）。
   - 现有 `lidar_fk_deskew.cpp` 按 URDF 默认顺序先扫重型机械臂体、再扫末端轻型体，每桶对 15 个 body 调用 `setPose`/`computeBoundingSphere`，且直接调用 `body.shape->containsPoint(world)` 触发红黑树内循环。
   - 实测将 `elfin_link3` 的 `2,598` 个凸包平面转为连续 SoA `double` 数组求值后，2,000 次命中耗时直接从 **`42.64 ms` 降至 `2.35 ms`（18× 加速）**；在 Orin ARM（Cortex-A78AE）上预计仍可保持 ~5–6 ms，留足 10 Hz 实时余量。

---

## 2. 给 Codex `gpt-6-astra` 的性能优化 OKR（`ST-3B` gen 3）

### Objective (O)

在不改变任何外围接口、配置参数与物理几何语义的前提下，消除 `FkDeskew` 中机械臂近场自掩膜的 CPU 瓶颈，使重自掩膜帧（约 `2,000–2,500` 机械臂命中点）在 x86 上压到毫秒级，为实机 Orin 10 Hz 实时运行预留充裕余量，并与 `bodies::Body::containsPoint` 保持 **0 偏差几何等价**。

### Key Results (KR)

- **KR1 — 重自掩膜 Release 基准达标**：
  - 在 `test_lidar_frontend.cpp` 新增真实 URDF 重自掩膜压测用例：**`2,200` 个真实机械臂体上/近表面点（覆盖 `elfin_link3` ≥ 800 点、`elfin_link2/4/5/6`、`suction_panel`、`eef_mount_adapter`）+ `10,000` 个背景点**，分别在 `padding_m = 0.0` 与 `padding_m = 0.02` 下执行（20 轮预热 + 200 轮采样，Release `-O3`）：
    - 均值 **`<= 3.0 ms`**，p99 **`<= 5.0 ms`**（当前线上同规模约 60 ms）；
  - 原有 `Deskew.PlaneAccuracyAndReleaseLatency`（20,000 背景点、100 桶移动）继续通过且保持均值 **`<= 2.0 ms`**、p99 **`<= 3.0 ms`**。
- **KR2 — 100% 几何等价与零回归**：
  - 新增点级等价单测：在 `padding_m = 0.0` 与 `padding_m = 0.02` 两种配置、静态与运动位姿下，对 **至少 `5,000` 个混合点**（覆盖全部 15 个碰撞体的内部、近表面 `±5 mm` 与外部背景）逐点比对优化后 `FkDeskew` 与参考 `bodies::Body::setPose + containsPoint`（逐体真实位姿），要求 **错判数 `== 0`**（`0 / >=10,000` 点）；
  - 原有全部 10 项 `test_lidar_frontend` gtest 用例一字不改、全部通过。
- **KR3 — 极简变更与零冗余保护**：
  - 代码修改**严格限定**在：
    - `src/luggage_perception/src/lidar_fk_deskew.cpp`
    - `src/luggage_perception/src/lidar_fk_deskew.hpp`（仅在确实需要时修改，能不动则不动）
    - `src/luggage_perception/test/test_lidar_frontend.cpp`
  - 净增代码量控制在 **`<= 160` 行**以内（测试除外 `<= 120` 行）。

### 明确方法（Exact Method — 必须按此路径实现）

1. **所有 `bodies::Body` 永久保持 Identity 位姿**：构造 `FkDeskew::Impl` 时完成 `setPadding(cfg.padding_m)`，之后 `process()` 中**彻底删除** `body.shape->setPose(...)` 与 `computeBoundingSphere(...)` 调用。
2. **构造期一次性预计算每个碰撞体的局部几何加速结构**：
   - 调用 `body->computeBoundingSphere(local_sphere)` 与 `body->computeBoundingBox(local_aabb)`（ROS `bodies::Body` 已包含 `padding_m`），缓存 `local_center`、`radius_sq`、`aabb_min - 1e-6`、`aabb_max + 1e-6`。
   - 若 `auto* cm = dynamic_cast<const bodies::ConvexMesh*>(body.get())`，提取连续 SoA `double` 半空间数组（`nx[], ny[], nz[], rmax[], rmin[]`，外法向与 `1e-9` 容差与 `libgeometric_shapes` 一致）：
     - `padding_m == 0.0`：`rmin[k] = rmax[k] = -planes[k][3] + 1e-9`；
     - `padding_m > 0.0`：用公开 API `getPlanes()` / `getTriangles()` / `getVertices()` / `getScaledVertices()` 为每张平面 `k` 匹配全部共面未缩放三角形 `t`（`|n·v0[i] + d0| < 1e-6`），令 `rmin[k] = min_t (n · sv[tris[3*t]]) + 1e-9`、`rmax[k] = max_t (n · sv[tris[3*t]]) + 1e-9`（若某平面无匹配三角形则标记该体回退至 `shape->containsPoint(p_local)`）。
   - **排序**：将 `impl.bodies` 按测试代价升序排列——原语（`BOX`/`SPHERE`/`CYLINDER`）最先，其次 `ConvexMesh` 按平面数升序（`suction_panel` 6–64 → `eef_mount_adapter` 146 → `elfin_link1` 658 → `elfin_link6` 841 → `elfin_base` 1024 → `elfin_link2` 1271 → `elfin_link4/5` 2088 → `elfin_link3` 2598）。
3. **每 FK 桶直接算传感器局部变换**（消除每点 `sensor_pose * p`）：
   - 对每个碰撞体计算 `sensor_from_local = sensor_pose.inverse() * T_body`，得 `sphere_center_sensor = sensor_from_local * local_center` 与 `local_from_sensor = sensor_from_local.inverse()`；
   - 若 `payload.mode == 2`，每桶预计算 `box_from_sensor = box_inverse * sensor_pose`。
4. **逐点四级过滤**（输入直接为传感器系 `p_sensor = point->xyz`）：
   1. 传感器系包围球快速拒绝：`(p_sensor - sphere_center_sensor).squaredNorm() > radius_sq` → `continue`（~1 ns，筛掉 95%+ 背景点且零矩阵乘法）；
   2. 变换到局部系：`p_local = local_from_sensor * p_sensor`；
   3. 局部紧致 AABB 拒绝：超出 `[aabb_min, aabb_max]` → `continue`（~3 ns，筛掉 `elfin_link2/3` 细长杆外 90%+ 空气点）；
   4. 精确判定：
      - 有 SoA 平面：按 8 或 16 平面分块循环（利于 SIMD + 早退），若任意平面 `dot > rmax[k]` 立即返回 `false`；同时累计 `uncertain |= (dot > rmin[k])`；全过则若 `!uncertain` 直接返回 `true`，仅在极少数（`<0.1%`）共面径向 padding 夹层中回退 `shape->containsPoint(p_local)`；
      - 无 SoA 平面（BOX 等原语）：直接调用 Identity 位姿 `shape->containsPoint(p_local)`。

### 严格边界与反膨胀红线（Hard Boundaries for Codex）

**严禁以下任何行为（出现即直接退回重写）**：
1. **严禁新增任何 ROS 参数、Config 字段、开关、环境变量、调试标志或统计字段**（`DeskewConfig`、`DeskewResult` 公共结构体保持零增删）。
2. **严禁引入近似几何、降面、降精度（float 截断）或放宽/收紧碰撞体边界**——必须 100% 等价于 `bodies::Body::containsPoint`。
3. **严禁新增多余抽象层/工具头文件/防护性样板代码**（不要拆新文件、不要写模板工厂/策略模式/多线程线程池/LRU 缓存/异常兜底路径/空指针防御套娃）。
4. **严禁修改白名单以外的任何文件**：不得碰 `observer_self_mask_node.cpp`、`lidar_admission_and_filter.*`、`CMakeLists.txt`、`src/uld_occ_observer/`、任何 launch/config/scripts/docs（仅最后按规范写简短 role note 与 `agent_complete.sh`）。
5. **严禁跑全量 `scripts/production/build.sh` 或 Gazebo**：Codex 仅需在 `/tmp` 下以 `-DCMAKE_BUILD_TYPE=Release` 编译并运行 `test_lidar_frontend` 验证 KR1/KR2，清理 `/tmp` 构建目录，提交干净 commit 后立即关闭 `ST-3B` gen 3。

---

## 3. 给 Cursor `grok-4.7` 的独立构建 + `ST-3D` gen 2 闭环验证与数据收集（`depends_on: ST-3B`）

在 `ST-3B` gen 3 提交并通过 Reviewer  diff 审查后，由独立 `test` 代理 **Cursor `grok-4.7`** 独占执行（严禁修改 `src/` 或 `scripts/`）：

### Phase A — 独立构建与离线回归门控

1. 执行独立干净生产构建：`scripts/production/build.sh --evidence docs/status/evidence/lidar_stage3_20261207/build_stage3_02`（要求 exit 0）。
2. 执行 `scripts/production/check_install.py`（要求 0 failures，确认 `libuld_occ_observer_core.a`/`io.a` 静态链接、`observer_self_mask_node` 已更新）。
3. 执行 `check_hot_path.py`（要求 `clock_sites == 4`）。
4. 在 `/tmp` 以 `-DCMAKE_BUILD_TYPE=Release` 独立构建并运行 `test_lidar_frontend`（全通过，原样记录 `G3A` 与新增重自掩膜压测/等价测试 stdout，结束后清理 `/tmp` 临时目录）。
5. 针对重建后的 `install/` 运行 `luggage_perception`、`luggage_mapping` 与 `scripts/production/test_lidar_evidence.py` 相关 pytest（要求 0 failures）。

### Phase B — 独占 Gazebo `G3-B` 纯雷达 V2 复测（2×：`obs_lidar_cpp_v2_03` / `obs_lidar_cpp_v2_04`）

严格遵循 `.cursor/rules/sim-lifecycle.mdc`（每次运行前后 `scripts/stop_sim.sh` + `pgrep` 零残留 + 严格 1 个 `/clock`）。
命令模板同 `ST-3D` gen 1，使用 `build_stage3_02/manifest.json` 与 `input_profile_stage3_lidar.yaml`。

- **必过硬门槛**：
  - `outcome == ENTRY_SURVEY_COMPLETE`、`capture_complete == true`、`residuals_after == []`、`lidar_evidence.verdict == PASS`；
  - 零 Python 雷达/深度门节点（`observer_lidar_node.py` / `observer_depth_node.py` 均为 0）；
  - `QUEUE_FULL == 0`、`ROBOT_NOT_SETTLED == 0`、`ROBOT_VELOCITY_EXCEEDED == 0`；
  - **端到端同分卷延迟**：p50 `<= 25 ms`、p90 `<= 50 ms`、p99 `<= 80 ms`（预期优化后进入 p50 `<= 20` / p90 `<= 35` / p99 `<= 60 ms`）；
  - **`self_mask` 单跳延迟（从录包实算并按 `robot_removed` 分桶报告）**：`<1000`、`1000..1500`、`>=1500` 三桶的样本数与 p50/p90/p99/max，要求 `>=1500` 重自掩膜桶 **p90 `<= 10 ms`、p99 `<= 15 ms`**（对比优化前 50–68 ms）；
  - `uld_occ_observer` `preparation_ms` 均值 `<= 14 ms`；
  - 4/4 视角零 IK 拒绝、`iz == 0` 占据格 `<= 4` 且全在壁脚/立柱线（零地板假支撑）；
  - V2 产品基线覆盖硬门槛：`unknown <= 12,000`、`all_free_columns >= 6,700/7,425`（同时忠实记录是否满足紧指标 `unknown <= 10,000`、`all_free >= 6,800`、`doorway_top <= 1,500` 及 View 2 OMPL 转移时长，不因 OMPL 随机轨迹差异阻断 Phase C）。

### Phase C — 独占 Gazebo `G3-C` 纯雷达三箱闭环（1×：`three_box_lidar_cpp_01`）

只要 Phase B 硬门槛 2/2 通过并完成干净清场，立即执行：
`ROS_DOMAIN_ID=7 scripts/production/run.sh python3 scripts/production/simulation.py --evidence docs/status/evidence/five_box_mixed_closed_loop/20261207/three_box_lidar_cpp_01 --semantic-deps /home/adamliao/work/elfin_humble_ws/third_party/python/pydeps-frozen --build-receipt docs/status/evidence/lidar_stage3_20261207/build_stage3_02/manifest.json --three-box --start --entry-survey-config scripts/production/config/entry_survey_v2.json --map-initialization observed-only --observation-sources lidar --profile-config docs/status/evidence/five_box_mixed_closed_loop/20261207/input_profile_stage3_lidar.yaml --capture-physics`

- **必收集数据清单（落盘到 `docs/status/evidence/lidar_stage3_20261207/st3d_g2/summary.md`）**：
  1. 端到端与 `self_mask` 分桶延迟表（含运动切片与带载荷掩膜帧的 `robot_removed`/`payload_removed` 分布、同分卷 e2e p50/p90/p99、硬门槛 `p99 <= 110 ms`）；
  2. `QUEUE_FULL`、`OUT_OF_ORDER`、`ROBOT_VELOCITY_EXCEEDED`、`lidar_evidence.verdict`、`capture_complete`、`residuals_after`；
  3. 三箱放置完整结果（每箱检测/抓取/规划/放置/物理落位结果，是否发生问题 #12 相机 YOLO 漏检——如实冻结 T2 证据，绝不降阈值）；
  4. `iz == 0` 地板假支撑检查与是否触发 `SETTLED_BOX_ADMISSION_REFUSED`；
  5. 放箱后 `PostPlaceExplorer` 雷达覆盖打分触发记录；
  6. 已放箱顶面高度/占据格在后续周期的保持率（如出现顶面侵蚀，明确给出触发帧与对应 T2 路径）。
