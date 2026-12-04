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

## 可选方向（均未执行）

1. 查感知尺寸为何系统性少 10%（三箱一致，像是标度或只量顶面内沿的问题），修测量或做与目录尺寸的对账。
2. 把保守包络的平面余量提到能覆盖测量偏差的量级（≥ 8–10%，而非固定 1 cm），让贴壁目标在准入阶段被拒。
3. 仅作对照实验：把 large 箱排在最前、放地板中央，可绕开这个问题，但不能代替 1 或 2。
