# 融合分支（`jerk5-observed-placement` @ `691b965d`）完整测试评测计划

- **owner**: `test/cursor/grok-4.7`
- **branch**: `jerk5-observed-placement`
- **base_code_revision**: `691b965d`（及本计划冻结提交）
- **target_runtime_prefix**: 主标准闭包 `install/`（`scripts/production/run.sh`）+ 持久化 `third_party/fast_lio_ws/install/`；仅 `-DBUILD_TESTING=ON` 的 C++ GTest/CTest 使用隔离前缀 `build-lidar-p0` / `install-lidar-p0`
- **status**: `ready_for_execution`
- **dispatch_channel**: 直接交接给 Cursor（不用 `agent_notify` / `OPEN.md`）

---

## 0. 目标与硬性边界

本轮整合把 **Claude（Route E `4.19°` 座面、`ceiling_z = 2.117`、资产契约 A、22 份 `frame_migration` 证明）**、**Cursor（P0 Veil/ROR、OCC 双门控、IMU Tier 1 `5°/s` 切片门）**、**`master` ST-1B（`luggage_planning`）** 统一标准编入了主 `build/` + `install/`，并将 FAST-LIO2 overlay 持久化迁入 `third_party/fast_lio_ws/`。

此前尚有**最关键的闭环验证缺口**：
1. IMU Tier 1 只测过单测和 `.npy` 点云投影，**从未开启 `imu_tier1_enabled:=true` 接进完整 `observer_self_mask_node -> uld_occ_observer` 端到端验证“急停消融收益”**；
2. P0/双门控此前是在旧 `Downloads/scene_tf.yaml`（`-1.80°` pitch + `2.01 m` 顶板 + Route E 修复前 `4.06°` 歪斜）下测的，**从未在「Route E `4.19°` + 水平 `scene_tf_site_20261210.yaml`（`2.117 m`）」下重测**；
3. `third_party/fast_lio_ws/` 迁移后尚未从新路径实跑一次 `teleop_jerk8` 全流。

### 硬性执行纪律
- **禁止修改主 `install/` 与产品代码默认值**：全程不改 `install/`、`imu_tier1_enabled=false`、`lidar_veil_filter_enabled=false`、`lidar_ror_enabled=false`、`lidar_free_ray_pullback_m=0.0`、`0.70/0.40/0.50` 等产品默认参数；运行前/后核验主 `install/` 关键文件指纹不变。
- **解释器与隔离域**：只用 `source scripts/setup/env.sh` 后的 `/usr/bin/python3`（保持 conda 停用）；离线 ROS 回放固定用 `ROS_DOMAIN_ID=62`；实时描述测试用 `LUGGAGE_TEST_ROS_DOMAIN_ID=137` 且结束后必须按 PID 回收测试节点。
- **Gazebo 顺序锁**：W1–W4 **禁止启动 Gazebo**；仅在 W1–W4 全部闭环后，方可进入 W5（必须先运行 `scripts/stop_sim.sh` 确认全机无并发 Gazebo，退出时再次 `stop_sim.sh` 回收）。
- **禁止源码文本断言**：所有离线/行为验收必须跑真实编译产物/节点/脚本，未取得有效样本一律如实标 `not_evaluated`。

---

## 1. 评测矩阵（W1 ~ W5）

### W1：标准化主 `install/` 与隔离 C++/Python 回归基线（零 Gazebo）
1. **主安装一致性**：
   - 执行 `bash scripts/production/run.sh /usr/bin/python3 scripts/production/check_install.py --output <ev>/check_install.json`，必须 `passed == true`（`380/380`，`failures == []`）。
2. **C++ 单元测试（在 `build-lidar-p0` 用 `-DBUILD_TESTING=ON` 对最新 `HEAD` 重编 `luggage_perception` + `uld_occ_observer` 并运行）**：
   - `./build-lidar-p0/luggage_perception/test_lidar_frontend`：**23/23 PASSED**（含 `ImuTier1.*` 5/5、`NoiseFilter.*` 5/5、`Deskew/Admission/Joints/Structure` 13/13）；
   - `uld_occ_observer` 16 项核心 CTest（同前列表，排除 4 项依赖缺失旧档案 `occ_o6_o7_20261029` 的历史用例并单独注明）：**16/16 PASSED**。
3. **Python 集成套件（通过 `scripts/production/run.sh` 跑在主 `install/` 上，`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`，`LUGGAGE_TEST_ROS_DOMAIN_ID=137` 并清理节点）**：
   - `src/luggage_description/test`（期望全绿、无 `frame_contracts` 缺证明报错）；
   - `src/luggage_gazebo/test/test_suitcase_visual.py`；
   - `src/luggage_packing/test/test_ems.py`、`test_placement_support_index.py`（单独验证 `test_placement_hull_gates.py` 并记录既有 `TestH3NodeAdapterLive::volume_evidence_unavailable=40` 无新增失败）；
   - `src/luggage_perception/test/eval/test_table_patch_icp.py`、`test_imu_tier1_replay.py`（验证 Route E 下静止重力倾角 `< 1.0°`）。
4. **Frame Contracts 与 FAST-LIO 隔离检查**：
   - `/usr/bin/python3 scripts/check_frame_contracts.py --mode baseline --output <ev>/frame_baseline`：**50/50 pass**；记录 `--mode migration` 的 `pending` 行数（预期 27/27）；
   - 主区 `colcon list` 不含 `fast_lio` / `livox_ros_driver2`；`source third_party/fast_lio_ws/install/local_setup.bash` 后 `ros2 pkg prefix fast_lio` 与 `livox_ros_driver2` 均指向 `third_party/fast_lio_ws/install/`。

---

### W2：融合底座（Route E `4.19°` + `scene_tf_site_20261210.yaml` `2.117`）下的 IMU Tier 1 + OCC 端到端评测（核心必做）

> **注意**：全程调用主标准 **`install/`** 中的 `observer_self_mask_node` 与 `observer_node`，只通过测试参数 YAML 覆盖开关（不修改源码默认）；scene 必须使用水平合规的 `src/luggage_description/config/scene_tf_site_20261210.yaml`（`ceiling_z = 2.117`），不再使用含 `-1.80°` pitch 的旧 `Downloads/scene_tf.yaml`。

#### 消融配置组（4 组）
| 配置 ID | `imu_tier1_enabled` (`gate=5°/s`) | `lidar_free_ray_pullback_m` | `prob_hit / prob_miss / occ_thres` | `veil / ror` | 说明 |
|---|---:|---:|---|---|---|
| **E0** | `false` | `0.000` | `0.70 / 0.40 / 0.50` | `false / false` | 融合后纯默认基线（Route E + `2.117`） |
| **E1** | **`true`** | `0.000` | `0.70 / 0.40 / 0.50` | `false / false` | **单因子验证 IMU Tier 1 急停丢片接入 OCC 的净收益** |
| **E2** | **`true`** | `0.030` | `0.70 / 0.40 / 0.50` | `false / false` | Tier 1 + P0 `3 cm` 回撤（对应原 `C0`） |
| **E3** | **`true`** | `0.030` | `0.60 / 0.40 / 0.65` | `false / false` | Tier 1 + 2-hit 门槛 + `3 cm` 回撤（对应原 `C1`） |

#### 评测样本
1. **实机主包 `/home/adamliao/work/robotarm_bags/teleop_jerk/teleop_jerk5`（锁步 `QUEUE_FULL=0`，分别记录 `t = 73.7 s` 峰值窗与全包结束快照）**：
   - 核验 `E1/E2/E3` 下 `/luggage/observation/lidar_status`：
     - `imu_tier1` 静止窗何时就绪（`bias_ready`）、`gyro_bias`、**`gravity_tilt_deg < 1.0°`（`gravity_unhealthy == false`）**；
     - 实际 `slices_dropped`、`max_residual_deg_s`、无误触发 `imu_gap`；
   - 按 `scene_tf_site_20261210.yaml` 下的 `box_a / box_b / box_c` 掩膜，对比 **`E0` vs `E1` vs `E2` vs `E3`**：
     - 箱顶空洞率（cavity/drop ratio）及相对 `E0` 变化；
     - 高位毛刺 `spikes_above_median_plus_2cm`（重点看 **`E1` 相对 `E0` 在急停窗口及全包是否显著降毛刺**）；
     - 通道新增误占列数、箱下 `unknown -> occupied` 幻觉数（**必须 = 0**）；
     - 与 D555 TSDF 的箱顶中位高度差；
     - 前端 `noise_filter_ms` + `occ_total_ms`（mean/P99）及 `QUEUE_FULL`（另补一组默认队列容量参考或记录锁步说明）。
2. **实机交叉包 `teleop_jerk6`（静机位、全程 `‖Δω‖ < 0.85°/s`）**：
   - 证明开启 `imu_tier1_enabled=true` 时，对正常/静机位扫描 **0 误丢片**，且 `E1` 与 `E0` 一致、不引入退化。
3. **仿真窗 `run03`（`sensor_window_6.db3`，`map1832 -> map1956`，232 帧）**：
   - 因 `run03` 数据窗无 `/livox/imu` 流（`imu_tier1` 按 `disabled/pending` 行为基线），重点复算主 `install/` 下的 `M0`（`176/475`，137 列丢失）、`C0`、`C1` 与 `build-lidar-p0` 归档完全一致（确定性 2/2 SHA 一致）+ 饱和格清空帧数复验。

#### 必出图（保存到 `<ev>/figs/`）
1. `fig1_e0_to_e3_top_and_aisle.png`：`teleop_jerk5`（`t=73.7 s` 与全包）`E0 / E1 / E2 / E3` 顶视与通道剖面；
2. `fig2_tier1_stop_transient_diff.png`：`E1 - E0` 空间差异图 + 急停窗切片丢弃时序对齐（直观展示 Tier 1 消掉的是哪部分急停毛刺、是否漏伤真实箱体）；
3. `fig3_occ_vs_tsdf_2117.png`：Route E + `2.117` 下 OCC（`E0/E1/E2/E3`）vs D555 TSDF 轮廓与箱顶高度分布；
4. `fig4_run03_parity_and_jerk6.png`：`run03`（`M0/C0/C1`）复现 + `teleop_jerk6`（`E0` vs `E1` 零误伤对照）。

---

### W3：持久化 `third_party/fast_lio_ws/` 端到端联调回归（零 Gazebo）
1. 严格按 [scripts/fast_lio/README.md](file:///home/adamliao/work/elfin_humble_ws/scripts/fast_lio/README.md) 从 **`third_party/fast_lio_ws/install/local_setup.bash`**（禁止使用 `/tmp/fast_lio_ws`）拉起 `fastlio_mapping`，用 `play_bag_to_fastlio.py` 回放 `teleop_jerk8`；
2. 用 `scripts/fast_lio/crop_and_bin_interior_occ.py --scene-tf src/luggage_description/config/scene_tf_site_20261210.yaml` 生成 `2.117` 1 cm 表面格，核对：
   - 点数/占据格/占据列数（对比基线 `29,113 / 29,353` 列、`top_z_p95 ≈ 2.117 m`）、无任何 `/tmp/fast_lio_ws` 依赖；
   - 评测结束清理运行产生的临时 `third_party/fast_lio_ws/src/FAST_LIO/PCD/scans.pcd` 与 `Log/*.txt`/`*.csv`，保持仓库工作区干净。

---

### W4：`2.117` 顶板契约、图集拒收门与规划端兼容验证（零 Gazebo）
1. 验证 `container_tf_publisher` 读取 `scene_tf_deploy_update.yaml` 与 `scene_tf_site_20261210.yaml` 均通过水平校验且发布 `ceiling_z = 2.117`（同时验证 `scene_tf_site_20261020.yaml` 被水平门正确拒绝）；
2. 验证安装态 `load_runtime_atlas` 与 `joint_operation` preflight 对旧 `2.01` `reachability_atlas_deploy_update*` 返回明确拒绝/退回标识（`atlas_scene_mismatch` / `ATLAS_REFUSED_ONLINE_IK`），不静默误用；
3. 在隔离域运行 `scripts/jerk5_observed_placement.py` 与 `ComputePlacement` 契约检查，核验 `height = 1.587` 与新几何哈希下无越界或崩溃。

---

### W5：单箱 Gazebo 闭环冒烟（仅在 W1–W4 全通过后执行，可选阻断分离）
1. 先执行 `scripts/stop_sim.sh` 确认无并行 Gazebo；在隔离域下按 `scene_tf_deploy_update.yaml`（`2.117`）启动单次仿真栈；
2. 验证项目（仅事实记录，**因 `2.117` 图集未重采，不得拿缺图集导致的规划超时判定感知失败**）：
   - Route E 修正后的 Gazebo `gpu_lidar` 经过主 `install/` 的 `observer_self_mask_node`（分别记录默认与 `imu_tier1_enabled:=true`）：确认自遮挡 0 漏点、门洞上方 `2.01 ~ 2.117 m` 舱顶真实区域不被错误裁剪、传感器与 OCC 正常产出 `VALID` 地图；
   - 单次 `ComputePlacement` 在新 `2.117` 观测 OCC 上可返回合法槽位（若触发图集拒绝导致整箱运动阻塞，须明确分列为“预期内的 `2.117` 图集待重采阻断”）。
3. 测试结束后执行 `scripts/stop_sim.sh`，核查无残留 ROS/Gazebo 进程。

---

## 2. 通过门控汇总（G1 ~ G6）

| 门控 | 判定标准 | 备注 |
|---|---|---|
| **G1 主安装与单测** | `check_install.py` **380/380**；`test_lidar_frontend` **23/23**；`uld_occ_observer` **16/16**；Python 集成测试零新增失败；`frame baseline` **50/50** | `TestH3NodeAdapterLive` 既有失败单列对照 |
| **G2 Tier 1 健康与门控有效** | `jerk5` 上 `E1/E2/E3` 的 `gravity_tilt_deg < 1.0°`（`gravity_unhealthy=false`），`bias_ready=true`，且 `jerk6` 零误丢片（`slices_dropped=0`） | 证明 Route E + Tier 1 在线闭环不误报/不误杀 |
| **G3 急停与 OCC 质量收益** | `teleop_jerk5` 上给出 `E0..E3` 完整定量表及 4 张对比图；箱下 `unknown -> occupied = 0`；无永久锁死；明确给出 `imu_tier1_enabled` / `C0` / `C1` 是否建议转默认的实证结论 | 不允许无数据拍板 |
| **G4 `run03` 确定性** | 主 `install/` 与 `build-lidar-p0` 上 `M0/C0/C1` 匹配列（`176 / 360 / 300`）2/2 SHA 一致 | — |
| **G5 FAST-LIO 持久化** | `third_party/fast_lio_ws/install/` 从零复现 `jerk8` 建图并在 `2.117` 格中达到与基线一致覆盖，仓库工作区无新增脏文件 | — |
| **G6 `2.117` 契约与隔离** | `2.117` 场景准入、旧 `2.01` 图集拒绝、W5 单次 Gazebo 冒烟完成并清场；主 `install/` 前后指纹 **0 变化** | W5 未跑或遇图集阻断时分项如实标状态 |

---

## 3. 必需交付物

1. **总评测报告**：`docs/status/FUSED_BRANCH_INTEGRATION_EVAL_20261210.md`（逐项给出 W1–W5 结果、G1–G6 判定、`E0..E3` 完整对比表、4 张图内嵌链接、及“是否推荐默认开启 IMU Tier 1 / C0 / C1”的明确建议）。
2. **证据包（`<= 150 MiB`）**：`docs/status/evidence/fused_branch_eval/20261210/`（含 `manifest.json`、各项 JSON 汇总、`figs/*.png`、主 `install/` 前后指纹对比）。
3. **测试角色笔记**：`docs/agents/test/2026-12-10_HHMM_fused-branch-integration-eval.md`。
