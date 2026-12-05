# 5 箱混合尺寸全链路闭环：未通过（2026-12-04）

## 运行

| 项 | 值 |
|---|---|
| 代码 | `57dc2497`（含 `feat/placement-policy-priority-20261203`），工作树干净 |
| 构建收据 | `docs/status/evidence/five_box_mixed_closed_loop/20261204/build_02/manifest.json`（passed，375 项安装检查通过） |
| 负载 | 12-03 两次 5/5 所用 n5 profile，仅改 `sequence_ids: [carryon, standard, large]` → carryon(8 kg) → standard(15 kg) → large(23 kg) → … |
| 命令 | `scripts/production/run.sh /usr/bin/python3 scripts/production/simulation.py --evidence …/20261204/n5 --semantic-deps third_party/python/pydeps-frozen --build-receipt …/build_02/manifest.json --start --box-count 5 --capture-physics --map-initialization observed-only --profile-config …/20261204/input_profile.yaml --observation-sources rgbd --domain 7 --case-disk-limit-gib 128 --campaign-disk-limit-gib 384 --boundary-resource-stop` |
| 时间 | 21:26:12 → 22:10:01（44 分钟） |
| 判定 | `INCOMPLETE`，`stop_classification = execution_failed`，`missing=[]`，`capture_complete=true`，`residuals_after=[]`，失败窗口与参考审计均 PASS |

## 逐箱

| 箱 | 尺寸类别 / 质量 | 准备 | 执行 | 结果 |
|---|---|---|---|---|
| 1 | carryon / 8 kg | 通过 | 通过，8 段腿 | 完成，放下（container 系目标中心 (0.545, −0.355, 0.654)，地板） |
| 2 | standard / 15 kg | 通过 | 通过，8 段腿 | 完成，放下（(0.085, −0.640, 0.668)，地板） |
| 3 | large / 23 kg | 通过，623 s | 第 4 段腿（带载转入）结束即拒，123 s | **失败**：`EXECUTE:CARRY_FAULT:ENDPOINT_CHECK_FAILED:MEASURED_JOINTS_MISMATCH` |

## 失败机理（证据链）

1. **端点检查**（`luggage_planning/joint_operation/motion.py:123`，容差 0.0100 rad）：第 3 箱第 4 段腿结束时实测关节
   `[4.522, −1.992, −1.240, 4.804, 1.604, 4.491]`，指令 `[4.522, −1.996, −1.239, 4.804, 1.578, 4.490]`——
   只有 `elfin_joint5` 差 **0.0268 rad（1.54°）**，其余 ≤ 0.004 rad。整次运行其余 35 次端点检查全部 ≤ 0.0021 rad
   （第 1、2 箱带载腿也在 0.0021 以内），所以不是随质量渐变的下垂，而是单次异常。
2. **物理接触**（`reference/*_contact.txt.gz`）：第 3 箱在 t=2412–2425 s 只与吸盘 `S20`、取件台接触；t=2480.9 s 起出现
   `pickup_box_0003_large::rim_collision_px ↔ airport_container_real::container_link::collision_mesh`，持续到 2483.8 s 的失败时刻。
   接触点换算到集装箱坐标系为 **y = −1.001 m、x ∈ [−0.058, 0.442]（跨度 0.500 m）、离箱底板 0.79 m**——即大箱子的一端
   顶在集装箱 **−y 侧壁**上，接触线长度正好等于箱子的短边 0.50 m。手臂被挡住，joint5 停在离终点 1.54° 处，检查按设计拒判。
3. **为什么规划认为放得下**：

   | 箱 | 目录尺寸 W×D×H (m) | 实测尺寸 (m) | 实测/目录 (W) | 保守包络 (m) | 目标中心 y（container 系） | 按目录尺寸的 −y 端 | 内半宽 |
   |---|---|---|---|---|---|---|---|
   | 1 carryon | 0.55×0.40×0.25 | 0.495×0.353×0.247 | 0.900 | 0.515×0.373×0.247 | −0.355 | — | — |
   | 2 standard | 0.70×0.45×0.28 | 0.631×0.418×0.277 | 0.901 | 0.651×0.438×0.277 | −0.640 | −0.990 | 0.985 |
   | 3 large | 0.80×0.50×0.32 | 0.719×0.487×0.316 | 0.899 | 0.739×0.507×0.316 | −0.605 | **−1.005** | 0.985 |

   - 感知给出的长边**一律是目录尺寸的 90%**（三箱分别少 5.5 / 6.9 / 8.1 cm），高度只少 1.2%。
   - 保守包络只在平面内加 1 cm，仍比真实碰撞体短 4–7 cm。碰撞体用的是目录尺寸：第 2 箱落地接触面 y 向跨度 0.700 m、
     第 3 箱撞墙接触线 0.500 m，都与目录尺寸一致。
   - 第 3 箱被规划为**叠放在第 2 箱之上**（目标中心 z=0.968，支撑比 0.63，贴着 0.60 的下限）、朝向 90°（长边沿集装箱 y）。
     按实测包络，−y 端在 −0.975，离侧壁 2.6 cm，所以准入通过；按真实 0.80 m 长边，−y 端在 −1.005，已进入侧壁 4 mm。
     第 2 箱只是刚好擦边放下（真实端 −0.990，离壁 1 cm）。

**结论**：不是合并/清理引入的回归，也不是执行器或检查器的问题——端点检查正确地拦住了一次真实的碰撞。
直接原因是放置目标按被低估约 10% 的实测尺寸选了出来；对 8 kg 的 carryon 这个偏差没有暴露，23 kg 的 large 箱叠放贴壁时暴露。
这是混合尺寸负载下**尺寸低估 + 保守余量不足**的产品问题，与 12-03/12-04 两次 5×carryon 成功并不矛盾（同样的偏差，目标恰好不贴壁）。

## 证据位置

- 运行清单：`docs/status/evidence/five_box_mixed_closed_loop/20261204/n5/manifest.json`、`driver/manifest.json`
- 失败腿记录：`n5/runtime/execution/7005727161429892_0d63b3af4f23ffc5/`（`01034`/`01038_motion_measured_joints.gz`、`01039_strict_motion_outcome.json.gz`、`*_settled_box_admission.json.gz`）
- 物理参考：`n5/reference/000040–000060_contact.txt.gz`
- 集装箱坐标约定：容器模型在世界 (−1.5, 0.6, 0)、偏航 180°，`container_link` 原点为外侧箱底，箱底板 z=0.53（`src/luggage_description/config/scene_tf_deploy_update.yaml`）；已用第 2 箱落地接触面 z=0.529 校验。

## 追问核证（2026-12-05）：误差还是设计、比例是否稳定、包络放大是否可行

**是设计缺口，不是随机误差。** `luggage_perception/luggage_box_estimator.py::estimate_box` 按设计只用顶面
RANSAC 平面的内点量宽深（高度 = 平面高度 − 台面高度），它对顶面量得是准的：large 箱网格
（`suitcase_loafbrr`，缩放到 0.80×0.50×0.32）离顶 8 mm 以内的点范围是 **0.719×0.488**，与感知给出的
0.719×0.487 逐毫米一致。该网格机身带圆肩、比顶面宽，而物理碰撞体是整机尺寸的盒，所以"顶面尺寸 ≠ 占位尺寸"。
现有余量策略（`src/luggage_planning/config/attachment_geometry.yaml`，`planar_padding_m: 0.01`）的注释写明它是
为覆盖裁剪偏差（约 10 mm）设计的；`match_catalog` 明确禁止用目录尺寸对齐测量结果。

**仿真里比例是稳定的。** 近期 8 次落位记录（`*_settled_box_admission.json.gz` 对目录尺寸）：

| 类别 | 样本 | 宽 实测/目录 | 深 实测/目录 | 高 实测/目录 |
|---|---|---|---|---|
| carryon | 6（跨 12-03、12-04 三次运行） | 0.901（标准差 0.000） | 0.927 ± 0.006 | 0.989 |
| standard | 1 | 0.901 | 0.929 | 0.989 |
| large | 1 | 0.899 | 0.974 | 0.989 |

这是本批仿真网格的性质；真实箱包不保证同为 0.90。

**包络目前并不统一。**

| 消费者 | 用的尺寸 |
|---|---|
| 运动规划：附着碰撞体（`motion/moveit_state_validity.py::_attach_payload_scene`）、舱口穿越检查（`joint_operation/aperture_crossings.py`） | 保守包络（实测 + 每面 1 cm） |
| 释放包络（`selected_pose_admission.py` 末段 `release_envelope_*`） | 保守包络 |
| 落位准入：hull、支撑、占格（`selected_pose_admission.py::_check`，入参来自 `placement_prior/requests.py` 的 `box_wdh`） | **实测尺寸，不加余量** |
| 物理碰撞体 | 目录尺寸 |

**放大 10% 不够。** 实测/真实 = 0.899，还原真实长边需要 1/0.899 − 1 = 11.2%；放大 10% 后大箱仍短 9 mm
（每侧 4.5 mm），贴壁目标仍会通过。放大 12% 并保留 1 cm 后：large 0.825×0.565（真实 0.80×0.50，宽多 2.5 cm、深多 6.5 cm），
carryon 0.574×0.415，standard 0.727×0.488。深向偏保守是统一比例的代价（large 深向只差 2.6%，carryon 差 12%）。

## 三条路线（均未执行；用户 2026-12-05 决定暂不改代码）

| 路线 | 改动 | 效果 | 代价 |
|---|---|---|---|
| A. 相对放大 + 统一包络 | 给 `PlanarPaddingPolicy` 加相对放大项（平面 12%，高度不变，保留 1 cm）；落位准入的 hull/支撑/占格切到保守包络；同步测试 | 按比例覆盖偏差，三种箱都够 | 深向偏保守；依赖"比例稳定"前提 |
| B. 只改配置余量 | `planar_padding_m` 0.01 → 0.05；准入同样切到保守包络 | 不动感知与包络代码 | 大箱深向多约 8.7 cm，明显过保守 |
| C. 改感知量机身最宽处 | 估计器取整机点云在顶面轴向上的投影范围，而不只是顶面内点 | 根治，1 cm 余量即可，真实机器人同样受益 | 感知侧需重新验证，改动面最大 |

容量粗算：5 箱混合（carryon、standard、large、carryon、standard）按 12% 放大后占地约 2.2 m²，箱底 2.93 m²，
理论可放；准入变严后能否在预算内找到位需实跑验证。仅作对照的绕行办法是把 large 箱排到最前放地板中央，
不能代替上述任一条。

## P 门（2026-12-05）：用真实尺寸规划——未得出结论（1/5，被既有的感知拒观测挡住）

用户 12-05 选择“先做 P 门”，并批准感知侧评测夹具。证据目录 `docs/status/evidence/five_box_mixed_closed_loop/20261205/`。

**夹具**（提交 `6ddeaab3`、`083aa840`、`788a76e0`）：驱动侧替换 W/D/H 走不通——消费者绑定
`luggage_perception/ros_suction_domain.py:78 require_matching_detection` 要求域记录的 `box_wdh` 与请求里
detection 的宽/深/高逐值相等（13 处调用）。改为感知侧：launch 参数 `eval_declared_size:=true`（默认关）让
`luggage_detector_node` 在检测消息和吸附域记录里都携带目录尺寸；夹具绑定 `/luggage/current_box` 宣布的箱身份，
真值缺失/属于上一箱/与实测相差超 15%–35% 时该帧不出检测；驱动只做见证（`DECLARED_SIZE_NOT_APPLIED`）。
`docs/architecture/privilege_boundary.md` 已把它记为例外 5。

**三次启动**

| 启动 | 收据 | 结果 |
|---|---|---|
| `n5_declared` | `build_01`（`6ddeaab3`） | 25 s `INCOMPLETE`：runner 的 readiness 命令也带了夹具标志（已修 `083aa840`） |
| `n5_declared_02` | `build_02`（`083aa840`） | 第 1 箱 prepare 1.9 s 被拒：`PREPARATION_REFUSED: observed domain and independent detection disagree` |
| `n5_declared_03` | `build_03`（`788a76e0`） | 11:11–11:28 共 17 分钟 `INCOMPLETE`，1/5；第 2 箱观测 30 s `COMPLETE_MATCHING_OBSERVATION_UNAVAILABLE` |

**第 3 次逐箱**

| 箱 | 尺寸 | 输入尺寸（实测） | prepare | execute | 结果 |
|---|---|---|---|---|---|
| 1 | carryon / 8 kg | 0.55×0.40×0.25（0.495×0.376×0.247） | 711.3 s | 174.4 s | 放下，container 系 (0.506, −0.380, 0.654)，地板 |
| 2 | standard / 15 kg | — | 30.0 s 拒 | — | 30 s 内没有有效观测，未发起 prepare |

对照 12-04 实测尺寸运行的第 1 箱：prepare 652.1 s，落位中心 (0.551, −0.365, 0.654)。真实尺寸下落位中心沿 x 移
4.5 cm、沿 y 向 −y 侧壁移 1.5 cm（两箱偏航都约 90°，长边沿 container y）：输入尺寸变大后规划结果确实不同，但单看
一箱看不出“离壁更远”的规律。

**第 2 箱失败机理**（`n5_declared_03/driver/0209_failure_detection_frame.cdr`、`0213_failure_top_domain.cdr`、`launch.log`、传感器包）

- 失败帧 `pca_reason=DETECT_COMPONENT_COVERAGE_LOW`、`support_reason=DETECT_SUPPORT_UNOBSERVABLE`；YOLO 1 个检出，
  置信度 0.266，bbox `[192, 3, 640, 303]`（640×360 画面里 448×300，明显大于箱体）。域一直无效，驱动因此没有发起
  detect（记录里没有 detect 请求）。
- 不是夹具拒绝：该窗口内感知日志没有 `declared-size fixture refused`；夹具的 6 次 `MEASUREMENT_MISMATCH` 都在
  第 1 箱搬运期间（wall 1796441069–1197），与观测无关。
- 场景正常：standard 箱生成位姿与 12-04 逐值相同（世界系 (0.559, 0.600, 0.993)，yaw 0）；箱顶深度全部有效；
  机械臂从 sim 955 s 起静止；静态像素与 readiness 期逐值相同（无曝光变化）。
- 同一签名此前出现过：11-19 GEN7 seed2（`final_qualification/20261119/FINAL_REPORT.md:39`，第 1 箱完成后
  standard 观测拒，30.002 s，同样两个原因）。属于既有、间歇的失效；12-04 实测尺寸运行的第 2 箱观测正常。
- 离线回放：用记录的 YOLO bbox 走 bbox 路径，`isolate_depth_component` 通过（coverage 0.378，门限 0.35，余量很
  小）。在线拒绝因此来自掩膜路径或当时入参；实例掩膜没有录进包，定因还缺这一项。

**结论**：P 门没有跑到关键箱（large），回答不了“真实尺寸是否足以放下大箱”。已得到的两点：(1) 真实尺寸输入有效，
第 1 箱的落位随之改变；(2) 混合序列另有一个与尺寸无关的阻塞点——standard 箱（第二个到位）观测被拒。按约定
未改产品代码、未重试、未合回 master，等用户定方向。
