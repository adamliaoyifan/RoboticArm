# S20研究记录入口

## Jetson stacked14 更新（2026-11-25）

本节描述当前实机入口；下方 2026-10-26 四箱说明作为历史记录保留。

- D555 驱动固定现场相机序列号 `419222302385`，通过现有 DDS-enabled librealsense/ROS2 获取同步 RGB-D。
- 吸取点使用当前识别箱顶的中心与方向；第 13、14 箱的规划外形固定为 `54×35×23 cm`、`54×36×23 cm`（含轮子）。按现场选择，以吸取中心对称建模；不推断轮子一侧的偏心，也不把名义尺寸写成新的传感器测量值。
- 统一抓取、携箱、放置及后续占位使用的名义尺寸与刚性吸附变换。保持有效观测、关节余量和三维 CAD 路径检查。
- `--place-slow-*`、`--return-slow-*` 根据对应动作子段的进度设置局部速度上限；区间外按原策略运行。尾段 30% 保护提前平滑进入，避免局部恢复速度与尾段保护硬切换叠加。调速不是力控，也不能消除真实干涉。
- 空载返回先验证脱离，然后比较直接返回、退出通道再返回，选择已检查候选中参考时间较短的路径；不承诺全局最优。保留关节速度/加速度约束和 TCP 高度下限。返回独立计时，不再沿用放置段的 4 倍时间拉伸。
- 插入至横移交界支持约 3 mm 局部圆滑过渡；重新检查通道偏离、CAD、关节余量、速度及加速度，不可行时保留原路径。
- 新运行默认共享 `runs/warp_cache_shared`，减少重复编译；显式 `WARP_CACHE_PATH` 仍优先。模型/版本变化仍可能重新编译。
- 感知进程必须报告 ready 才进入运动流程；启动失败、断管时可清理本会话相机进程。

现场确认取消额外 20 mm 下压后，实机命令必须显式包含 `--contact-offset-z-m 0.0`。当前基础配置仍保留历史默认值，不应忽略这个覆盖参数。以下只是参数形式示例，需在底座及来料恢复正确、控制器和吸盘状态已核对后才由现场操作员执行：

```bash
./s20-run run --task-mode stacked14 --stack14-region both --rounds 2 \
  --contact-offset-z-m 0.0 --native-backend servoj_replay \
  --native-speed-scale 1.0 --place-speed-scale 1.0 --return-speed-scale 1.0 \
  --place-slow-stage HORIZONTAL_INSERT --place-slow-start 0.25 \
  --place-slow-end 0.65 --place-slow-scale 0.4 --place-slow-ramp-s 1.0 \
  --return-slow-stage HORIZONTAL_EMPTY_SHIFT --return-slow-start 0.35 \
  --return-slow-end 0.85 --return-slow-scale 0.5 --return-slow-ramp-s 0.4 \
  --execute
```

这里的 14 箱是预摆 12 箱加两轮待抓箱。接着处理第二箱时使用 `--rounds 1` 和真实已提交的第一箱 `--scene-state`，不能用空场景覆盖已放好的箱子。只有在实际摆放与记录一致时，旧占位文件才有效。

2026-11-28：右侧第二箱的支撑优化已并入 `deployment/current_profile.json` 默认两箱配置；`--task-mode stacked14 --stack14-region both --rounds 2` 的第二轮与专用配置 `deployment/right_middle_supported_profile.json` 使用同一放置规则，第一轮不受此开关影响。以记录的第一箱为邻居，候选约向舱内加深 13.4 cm、向右平移 13.0 cm，模型横向净距 3 cm；仅为几何方案，不是物理稳定性证明。专用配置仍可用于单独测试第二箱：使用 `S20_PROFILE=/绝对路径/right_middle_supported_profile.json`，不要再传 `--task-mode` 覆盖该配置。完整两箱流程自动沿用本轮第一箱状态计算右箱间距。箱底、轮子、真实重心、摩擦及底箱形变未被该投影支撑计算验证。

验证范围：会话中有两箱完整实机完成记录；后续圆滑转向、新右侧落点的证据为离线规划与单元测试，不代表已经全部实机验收。`20018` 仅是命令拒收结果，应同时查控制器 FSM、错误码和现场接触；不自动复位、使能、调低碰撞灵敏度或重试运动。

无运动测试（在 `experiments/s20_online_mixed8_20261024` 下）：

```bash
PYTHONPATH="$PWD/deployment:$PWD" python3 -m unittest -v \
  deployment.test_nominal_box_model deployment.test_servo_local_speed \
  deployment.test_servo_tail_speed straight_place.test_insert_shift_blend \
  straight_place.test_supported_right_candidate
```

本仓库不包含现场运行日志、原始相机数据、Warp 编译缓存、FCL 安装目录或外部 Newton 环境。部署仍需原有现场依赖、SDK、标定和示教文件。

---


## 当前在线抓放代码（2026-10-26）

本节是本聊天当前真机主线。下方旧RL、32/41件及其他聊天结果仍独立保留，不是当前执行器的依赖或验收。

在工作区根目录使用：

```bash
./s20 config                 # 查看当前配置，不访问设备
./s20 run --help             # 查看全部启动参数
./s20 run --execute          # 四件现场抓放，保留1/2/3人工确认
./s20 run --vacuum-feedback digital --execute  # 同一流程，DI0反馈监督
./s20 plan --observation /完整路径/已记录的observation目录
```

- 唯一短入口：[s20](../../s20)。旧online_session命令仍兼容；短入口不包含自动使能、松泵或故障重试。
- 当前配置：[current_profile.json](../../experiments/s20_online_mixed8_20261024/deployment/current_profile.json)。相机/模型、空间与路线参数、默认启动选项集中于此。新会话加载，运行中的进程不热改；显式命令行启动选项优先。
- 新运行结果统一放在`experiments/s20_online_mixed8_20261024/runs/`；用户显式--output可覆盖。旧运行目录/证据不搬动。每轮会话result.json记录配置快照、真实CLI选项和阶段耗时。
- 标定与示教不混入普通算法参数：`deployment/scene_tf.yaml`、`site_robot.urdf`、`pick_waypoints.json`保持原路径。

### 模块边界

以下路径均位于`experiments/s20_online_mixed8_20261024/`。

| 责任 | 当前源文件 |
| --- | --- |
| 本机流程、异步衔接、占据提交 | `deployment/online_session.py` |
| Jetson相机生命周期、真实配对帧 | `deployment/camera_session.py`、`camera_receive.py` |
| 观测流程与RGB-D转换 | `deployment/observe_current.py`、`received_to_observation.py` |
| YOLO分割、顶面/尺寸、中心吸取 | `perception/yolo_sim_perception.py`、`envelope_grasp.py`、`grasp_interface.py` |
| 稀疏贴边候选与横放优先 | `deployment/planning_candidates.py`、`straight_place/contact_layout.py` |
| 抓取准备、稀疏CAD采样 | `deployment/prepare_observed_pick.py`、`pick_reference_recorder.py`、`observed_collision.py` |
| 持箱/空载求路、独立规划实例 | `deployment/prepare_observed_place.py`、`straight_place/async_sparse_place.py`、`optimized_cycle_place.py` |
| 事件与参考组合 | `deployment/compose_cycle.py` |
| 官方SDK执行及真空/人工确认 | `deployment/native_cycle_bridge.py`；`s20-device`和`s20-interfaces`为远端入口 |
| 诊断与离线实验，不是主流程入口 | 历史ServoJ执行器与诊断脚本已在2026-11-13整理中删除； ServoJ参考准备保留在`deployment/servoj_reference.py` |

当前行为：YOLO11m-seg→上表面/中心吸取→抬升/示教入舱→异步候选与IK/CAD→先伸入、再横移、最后下放→释放确认→竖直上抬20cm→空载返回。水平每侧5cm代理余量，实际底面支撑另算；5cm高度归并尚未启用。当前是贪心/数值规划，不是RL、严格GSIP/KC复现，也不把现用LM路径称cuRobo V2后端。

监督模式共用同一代码：`operator`为1确认空载、2确认吸稳/入舱交接、3确认释放与支撑；`digital`按当前DI0高有效约定，吸附须DI0=1且DO=10稳定1秒（最多等待30秒），运动中失吸停止，释放等DI0=0。两版共同DO时序为吸附10，释放先01持续0.2秒再00，之后分别等人工或DI反馈；数字输入不是支撑/落稳检测，也不提供独立机器人安全认证。DI0恢复由用户报告，本轮未操作泵验证实际对应关系。速度数值与路径不因监督模式变化。

规划依赖仍借用`experiments/s20_greedy_async_20261023`、`s20_newton_update_20261020/runtime13`及`reproductions/ludan_greedy_20261023`；这些外部依赖尚未抽成独立可安装包，不能单拷deployment就称完整部署。主机规划Python仍为`reproductions/nvidia_curobo_v2_20261023/.venv/bin/python`，其目录名不代表每次都执行cuRobo。

### 证据与历史

- 最新“先伸入再横移”四份实测输入离线准备：[depth_then_shift_20261026](../../experiments/s20_online_mixed8_20261024/depth_then_shift_20261026/)。不是四件真机通过。
- 四周余量/释放后直升：[release_lift_padding_20261026](../../experiments/s20_online_mixed8_20261024/release_lift_padding_20261026/)。保留第一次trace失败及修正。
- 横放排序：[horizontal_order_fix_20261026](../../experiments/s20_online_mixed8_20261024/horizontal_order_fix_20261026/)。
- 检测模型比较与顶面平行假设修正分别在`detector_comparison_20261026/`、`round2_plane_fix_20261026/`。
- 部分证据链接仅在原现场工作区有效。源码库不含全部图像/视频/原始日志、密码密钥、环境、第三方整树、权重、SDK二进制、其他机器人和旧32/41箱项目。历史研究日记已于2026-11-13整理中移除。

## 其他研究与原始记录

先看[迭代记录和精选可视化](showcase/README.md)。当前推荐结果集中在桌面 `S20研究/01当前推荐`，原生Isaac入口在 `03原生环境与参考`。

- [当前执行状态](active_current.json)
- [完整技术流水](TRACK.txt)
- [论文和源码阅读范围](placement_source_review.json)
- [历史交接](handoff/)

`showcase/` 内的README、媒体和参数摘要可整体用于后续GitHub展示；原始实验、失败和权重仍保留在工作区。


## 2026-11-30：新增 MoveIt 离线后端

默认仍为 `--planner-backend custom`；`s20-run plan` 可选
`--planner-backend moveit`。新后端支持 stacked14 离线预检，拒绝实机
`--execute`；现有执行桥不变。两套流程共用箱位、支撑优化和最终校验。
MoveIt 使用 Pilz LIN/PTP 与 OMPL，原 FCL 保留复核。初测未加快端到端
预检，具体命令、边界和限制见 deployment/MOVEIT_OFFLINE.md，数据见
records/S20/moveit_implementation_20261130.json（均相对 shiki 根目录）。

- 2026-11-30 MoveIt offline optimization: `moveit_optimization_20261130.json`; two-round preflight 41.05/12.06 s in a single sample, original checks/rate limits retained, custom regression unchanged. Offline previews do not execute the robot.

- 2026-11-30 MoveIt supervised execution entry added via the existing native/servoj_replay bridge. Requires fresh observation; 36 tests and fake-SDK two-round/fault checks passed. No physical MoveIt test was performed. See `moveit_execution_comparison_20261130.json` and deployment/MOVEIT_OFFLINE.md.

- 2026-11-30 MoveIt initial-lift support contact mapping corrected; see `moveit_support_fix_20261130.json`. Native measured-depth checks retained, 40 tests and two-round offline/fake-SDK validation passed.
