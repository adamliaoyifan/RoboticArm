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

## P 门（2026-12-05）：用真实尺寸规划——3/5，large 箱叠放成功，第 4 箱找不到可采纳落位

用户 12-05 选择“先做 P 门”，并批准感知侧评测夹具。证据目录 `docs/status/evidence/five_box_mixed_closed_loop/20261205/`。

**夹具**（提交 `6ddeaab3`、`083aa840`、`788a76e0`）：驱动侧替换 W/D/H 走不通——消费者绑定
`luggage_perception/ros_suction_domain.py:78 require_matching_detection` 要求域记录的 `box_wdh` 与请求里
detection 的宽/深/高逐值相等（13 处调用）。改为感知侧：launch 参数 `eval_declared_size:=true`（默认关）让
`luggage_detector_node` 在检测消息和吸附域记录里都携带目录尺寸；夹具绑定 `/luggage/current_box` 宣布的箱身份，
真值缺失/属于上一箱/与实测相差超 15%–35% 时该帧不出检测；驱动只做见证（`DECLARED_SIZE_NOT_APPLIED`）。
`docs/architecture/privilege_boundary.md` 已把它记为例外 5。

**五次启动**

| 启动 | 收据 | 结果 |
|---|---|---|
| `n5_declared` | `build_01`（`6ddeaab3`） | 25 s `INCOMPLETE`：runner 的 readiness 命令也带了夹具标志（已修 `083aa840`） |
| `n5_declared_02` | `build_02`（`083aa840`） | 第 1 箱 prepare 1.9 s 被拒：`PREPARATION_REFUSED: observed domain and independent detection disagree` |
| `n5_declared_03` | `build_03`（`788a76e0`） | 17 分钟，1/5：第 2 箱 standard 观测 30 s `COMPLETE_MATCHING_OBSERVATION_UNAVAILABLE` |
| `n5_declared_04` | `build_04`（`abe05146`） | 4.5 分钟被拆：运行期间我往战役目录写了文件，指标监视器报 `CONCURRENT_CAMPAIGN_WRITER`。操作失误，非产品问题 |
| `n5_declared_05` | `build_04`（`abe05146`） | 51 分钟（11:53–12:43），3/5：第 4 箱 prepare `SEARCH_INCOMPLETE` |

**第 5 次逐箱**（落位为最终物理位姿，container 系）

| 箱 | 输入尺寸（实测） | prepare | execute | 结果 |
|---|---|---|---|---|
| 1 carryon / 8 kg | 0.55×0.40×0.25（0.4955×0.3789×0.2471） | 664.2 s | 174.8 s | 放下，(0.465, −0.420, 0.654)，地板 |
| 2 standard / 15 kg | 0.70×0.45×0.28（0.6307×0.4179×0.2768） | 664.1 s | 194.5 s | 放下，(−0.001, −0.621, 0.669)，地板 |
| 3 large / 23 kg | 0.80×0.50×0.32（0.7189×0.4871×0.3164） | 764.4 s | 392.7 s | 放下，(0.051, −0.572, 0.969)，叠在 standard 上，倾角 0.0° |
| 4 carryon | — | 16.2 s 拒 | — | 未搬，仍在取件台 |

实测尺寸比值与 12-04 逐项一致（W 0.901/0.901/0.899）。**关键对照**：12-04 实测尺寸运行里 large 箱同样叠在
standard 上，但搬运时 `rim_collision_px` 顶在集装箱 −y 侧壁；这次真实尺寸下它平放落下，长边 −y 端在
−0.972，离壁（内半宽 0.985）1.3 cm——真实尺寸的保守包络（再加 1 cm）只剩 3 mm 余量。也就是说，只要规划器
知道箱子的真实长度，这一个失败点就不出现（单次运行）。参考审计对三箱 PASS。

**第 4 箱为什么没放下（`SEARCH_INCOMPLETE`）**（`n5_declared_05/driver/0395_prepare_response.cdr` 的 trace）

- prepare 14.5 s 结束（预算 1200 s，搜索本身用时 5.2 s）。搜索模式 batched、放置策略 priority、层调度
  `actual-support-layer-v1`；floor、upper、floor_continuation 三个阶段都进入过。
- 候选池有 2280 个位姿 / 850 个位置（837 个在地板、13 个叠在第 1 箱上；container 系 x∈[−0.525, 0.515]、
  y∈[−0.685, 0.315]），实际只尝试了 63 个位置（90 个位姿），尝试过的位置横跨整个 x 范围。
- 已尝试的分支 164 个：110 个被几何预筛拒绝（`BOUND_PLACE_TARGET_COLLISION`：进场/释放包络与已占体素相交，
  `place_entry` 每个候选 12–117 条、相交量 4.3–69 mm）；54 个被落位准入拒绝（38 ×
  `release_envelope_volume_occupied`、12 × `release_envelope_volume_unknown`、4 × `volume_occupied`）。
- 接触质量：158 个提案里 154 个通过，4 个 `CONTACT_CENTRE_SEARCH_INCOMPLETE`（响应里的 4 条 unresolved
  contacts，各 8 个未证格）。
- 终止原因：位置源报告耗尽（`NO_REMAINING_LAYER_ALLOWANCE`，110 轮），而槽位/原生/分支预算 32/64/32 一个
  没用，787 个位置没轮到。这是“搜索提前收口”，不是“证明放不下”；层预算调度为什么在只试了 7% 位置时就
  报耗尽，还没有查。实测尺寸运行从未跑到第 4 箱，这里没有对照。

**standard 箱观测被拒：根因**（用户选择“先查因”；离线证据在 `20261205/analysis/`）

1. 语义后端是 `yolo_world`（框填充）：实例掩膜就是 YOLO 框的实心矩形（第 5 次启动的录制直接可见：实例掩膜
   只有 1 个 id、外接框等于 YOLO 框、填充率 1.000，backend 字符串 `bbox_fill:`）。
2. YOLO-World（`yolov8s-world.pt`）对 standard 箱的检出很弱：第 3 次启动失败帧里只有一个松框
   `[192, 3, 640, 303]`（448×300），置信度 0.266；箱顶只占框的 38%，平台占 46%。用录下的 RGB 离线推理，
   先按分割器的做法把底部 15% 行涂灰，得到**逐值相同**的 `(0.266, [192, 3, 640, 303])`。
3. 检测器走掩膜路径时用整个掩膜内深度的中位数定种子深度，落在平台 970 mm 而不是箱顶 701 mm；±30 mm 带内
   最大连通域 39,712 px，占框的 29.6% < 35% → `COMPONENT_COVERAGE_LOW`
   （`replay_coverage.py` 对第 3 次启动的深度回放，结果 `n5_declared_03_coverage.json`）。同一帧若无实例掩膜
   走 bbox 路径（种子取框中央 30%）则 701 mm、37.8%，勉强通过。
4. 时好时坏的原因：对同一张图做 ±2–4 px 平移或 ±2/255 亮度扰动，YOLO 的输出在“只有松框”“松框+紧框（置信度
   高低不定）”“无检出”之间跳变（`yolo_offline_sensitivity_probe.txt`）；同一进程与跨进程重复推理完全一致
   （`yolo_offline_determinism.txt`）。检测器选框规则是“置信度最高，其次面积大”，松框置信度高时就被选中。
   carryon 箱稳定得多（置信度 0.64–0.67、紧框 234×170），所以第一箱从未出问题。
5. 拒绝是稳态的：30 s 观测预算（`operation_pickup.observe` 的默认上限）内每帧同样被拒 →
   `COMPLETE_MATCHING_OBSERVATION_UNAVAILABLE`。`DETECT_SUPPORT_UNOBSERVABLE` 只是顶面失败后的占位字段，
   不是独立故障。
6. 同一签名 11-19 GEN7 seed2 已出现过（`final_qualification/20261119/FINAL_REPORT.md:39`）。第 5 次启动
   standard 箱观测正常（实测 0.6307×0.4179×0.2768，与 12-04 逐毫米一致），那次没有被录到，无法直接看它的框。

**结论**

- P 门回答了它要回答的问题：12-04 的 large 箱撞壁失败由“实测尺寸只有真实尺寸的 90%”足以解释；给规划器真实
  尺寸后，同一场景下 large 箱叠放成功。它不证明 5 箱能放下。
- 混合序列还有两个与尺寸无关的阻塞点：(a) standard 箱（第二个到位）观测间歇被拒——YOLO-World 对它检出弱且
  不稳，框填充掩膜 + 掩膜路径取全体中位数把松框变成拒绝；(b) 第 4 箱搜索提前收口——850 个候选位置只试了 63 个，
  已试的全部因进场/释放包络与已占体素相交或准入拒绝而失败，随后位置源报 `NO_REMAINING_LAYER_ALLOWANCE`。
- 按约定未改产品代码；分支 HEAD `abe05146`，master 未动。合回 master 仍待用户确认。

## 观测拒绝的修复与第 6 次启动（2026-12-05）

用户选择“先修观测拒绝”。改动（提交 `626a708e`，仅感知侧）：

- `luggage_perception/instance_depth_component.py`：掩膜路径的种子深度改取掩膜中央区（与 bbox 路径同一规则），
  中央有效深度不足时才退回整个掩膜。松的框填充掩膜不再把种子落在平台上。
- `luggage_perception/semantic_segmenter.py`：被采纳的货物框彼此嵌套时，取其中最小的、面积不小于最大框 25% 的
  那个（外层框记 `outer_cargo_with_inner`），不再按置信度选；不嵌套的框仍取置信度最高的。

离线验证（`20261205/analysis/observation_fix_offline_check.txt`，用第 3 次启动的深度图）：

| 情形 | 修复前 | 修复后 |
|---|---|---|
| 只有松框（第 3 次启动实录，`[192, 3, 640, 303]`） | 种子 970 mm，覆盖率 0.296，拒绝 | 种子 701 mm，覆盖率 0.378，通过（贴 35% 门限） |
| 松框 + 箱体检出（探针平移 +2 px） | 选松框 | 选箱体框，覆盖率 0.816 |
| 三层嵌套（探针平移 −2 px） | 选最外框 | 选箱体框，覆盖率 0.811 |

对照：合成场景里旧代码种子落在平台并被拒，新代码落在箱顶并通过。新增 6 个单测。覆盖不到的情形：YOLO 完全无检出
（探针里出现过一次），没有框可用，观测仍会被拒，需要换视角的恢复机制。

**第 6 次启动**（`n5_declared_06`，收据 `build_05` = `626a708e`，14:23–15:17 共 53 分钟，`INCOMPLETE`，3/5）

| 箱 | 输入尺寸（实测） | prepare | execute | 结果（container 系） |
|---|---|---|---|---|
| 1 carryon | 0.55×0.40×0.25（0.4955×0.3687×0.2471） | 633.1 s | 151.9 s | 放下，(0.527, −0.389, 0.654)，地板 |
| 2 standard | 0.70×0.45×0.28（0.6308×0.4371×0.2768） | 280.2 s | 311.6 s | 放下，(0.051, −0.621, 0.669)，地板 |
| 3 large | 0.80×0.50×0.32（0.7198×0.4855×0.3164） | 689.8 s | 309.1 s | 放下，(0.099, −0.558, 0.969)，叠在 standard 上 |
| 4 carryon | 0.5014×0.3609×0.2471 | 622.4 s 拒 | — | `SEARCH_INCOMPLETE`，未搬 |

standard 箱观测正常；失败窗里第 4 箱的 252 帧检测全部有效（录制窗口只覆盖首尾，standard 的观测段没有被录到，
所以这次运行只能说明“没有回归、没有再现”，不能直接展示修复在失败帧上的效果）。

**第 4 箱这次的搜索过程**（`n5_declared_06/driver/0392_prepare_response.cdr`）：prepare 跑了 620.8 s，终止原因
`SLOTS_CAP`（槽位 32/32、原生 64/64 用尽）。候选池 1244 个位置（918 地板 + 322 叠放，x∈[−0.525, 0.515]、
y∈[−0.765, 0.315]），尝试了 105 个；165 个落位通过准入、174 个接触提案通过；96 条 `LOCAL_PHASE_SEARCH_INCOMPLETE`、
64 个原生候选、47 个“已准入未物化”；准入拒绝 49 × `release_envelope_volume_occupied`、15 × `outside_hull`、
8 × `volume_occupied`、6 × `release_envelope_volume_unknown`；预筛拒绝 54 × `BOUND_PLACE_TARGET_COLLISION`。
即：有可采纳的落位和吸附接触，但没有任何一个在槽位/原生预算内拿到可认证的搬运路线。与第 5 次启动
（5 秒后 `NO_REMAINING_LAYER_ALLOWANCE`）是同一类结果的两种收口方式。

## 第 4 箱路线搜索的诊断（2026-12-05，只诊断，未改产品代码）

用户选择“查第 4 箱路线搜索”。全部结论来自第 6 次启动的实录离线复算，没有重跑仿真。

**方法**

- 原生复现：仓库自带的 `operation_local_phase_replay` 用实录的 `CheckOperationLocalPhaseV1` 请求（场景、种子、预算原样）
  重放，8 个抽样请求的结论与线上逐个一致（理由、处理的种子、分支数）；模型哈希 `00d42e72…` 与请求一致。
- 逐种子取证：V1 阶段服务只返回计数，不返回每个种子败在哪一步、碰到了什么。我在仓库外（`/tmp`，源码已存入证据目录）
  写了一个探针，用同一份未改动的 `Checker`（`operation_local_checker.hpp`）每个种子单独跑一遍，读出它内部的
  `seed_outcomes`、`phase_counts`、`contact_samples`。第 1/3/4 箱全部 93 个失败的 PLACE 请求、744 个种子都跑了。
- 体素状态：解码 `observer_read_cells` 的 9 页响应（75×99×74 格，0.02 m），得到每格 unknown/free/occupied。

**发现 1：96 条“局部阶段搜索未完成”其实是“搜索完成、全部被拒”**

| 箱 | PICK | PLACE 成功 | PLACE `NO_LOCAL_BRANCH` |
|---|---|---|---|
| 1 carryon | 12 | 14 | 4 |
| 2 standard | 4 | 5 | 0 |
| 3 large | 4 | 11 | 4 |
| 4 carryon | 26 | 0 | 85 |

第 4 箱的 85 次 PLACE 调用每次都把 8 个种子处理完（`complete=true`），耗时 0.42/1.07/1.53 s（最小/中位/最大），
预算 2.0 s，没有一次 `DEADLINE`。**每条边 2 秒的预算不是原因。**

**发现 2：第 4 箱的 PLACE 为什么全败——85 个请求全是“carryon 叠到 large 箱顶上”，3 层共 0.85 m，顶板下没有抬手空间**

680 个种子的失败阶段与碰撞对（探针）：

| 阶段 | 种子 / 请求 | 碰撞对 | 位置 |
|---|---|---|---|
| 释放后抬起（place_departure） | 561 / 75，其中 553 个记到顶板 | `airport_container_real / elfin_link5` | 接触点 z=2.117–2.118（顶板下表面，碰撞网格 2.077–2.118），此时 TCP 在 1.630 |
| 下压到接触位（place_contact） | 39 / 24 | `elfin_link2 / <large 箱>` | large 箱顶面 z=1.126–1.130，TCP 在 1.430–1.455 |
| 入场位姿 IK 无解（place_entry） | 80 / 10 | 无（IK 过程中一次有效性检查都没发生） | 目标在 container (0.175–0.255, −0.525…−0.545)，是评估过的目标里离臂基座最远的一组 |

几何：TCP 接触位 = 箱顶 = 1.430；入场 = 接触位 +0.15 = 1.580；出场 = 接触位 +0.25 = 1.680。入场位姿刚好不碰顶板
（按同一臂姿推算余量约 1 cm），出场要求再高 10 cm，抬到 1.631 时腕部（link5）顶到顶板，差 4.9 cm。
即在这个位置，释放后 0.25 m 的抬升只容得下支撑面 ≤ 约 1.08 m 的落位——两层可以（large 叠 standard：接触位 1.18，
所以第 3 箱成功；5×carryon 第 5 箱叠第 1 箱同理），三层不行。不是箱壁，不是已放箱子的包络（39 个种子除外），
不是可达性（除最远的 10 个请求）。

**发现 3：地板上为什么一个候选都没有——尝试过的 62 个位置全被拒，池子里约 210 个空得下的位置从未被尝试**

- 候选池 1244 个位置（地板 918、叠放 322）。地板位置只尝试了 62 个：1 个贴 −y 壁（y=−0.71，`outside_hull`），
  其余都在 y ≥ 0.035。
- 地板层的准入评估 132 个（位置×朝向）：通过 54，拒绝 78（49 × `release_envelope_volume_occupied`、
  15 × `outside_hull`、8 × `volume_occupied`、6 × `release_envelope_volume_unknown`）。通过的 54 个（中心
  y=0.20–0.315）进入局部包络预筛后**全部** `BOUND_PLACE_TARGET_COLLISION`（41 个只在进场位、13 个进场+释放位）。
  与它们相交的碰撞盒里按 0.02 m 采样 166,130 个格子点：139,753 unknown、26,513 free、0 occupied
  （free 是碰撞盒外扩 2 cm 后落到相邻自由格上的点）。
- unknown 带的位置（第 4 箱快照）：进场位高度 z 0.73–0.98 m 内，下边界是两段斜线——x 从 −0.74 到 +0.16 m 时由
  y=0.43 m 升到 0.64 m，x 从 +0.26 到 +0.66 m 时由 0.45 m 升到 0.54 m；释放位高度 z 0.61–0.73 m 内从 y ≥ 0.60 m 起；
  z ≥ 1.05 m 内从 y ≥ 0.42 m 起。已放箱子的占据体在 +y 侧的面：carryon 到 y=−0.085、large 到 −0.145。
- 从未尝试的 856 个地板位置里，按同一份体素加余量粗筛（占据体 +5 cm、unknown +2 cm、0.57×0.42 包络），
  约 210 个（位置×朝向）空得下：左侧条带 99 个（x −0.465…−0.205，y −0.645…0.235，例如 (−0.465, −0.645)），
  x ≥ −0.2 的 112 个（y 0.115–0.255）。它们能否通过准入的释放包络、接触质量、可达性、原生局部阶段和
  连接搜索**没有验证**。

**发现 4：unknown 带是观测覆盖缺口，不是实物**

- 同一带在第 1 箱的快照里就有（当时 unknown 格 106,000/549,450 = 19.3%），随作业过程中臂上相机的观测逐步缩小
  （第 2/3/4 箱 66,628 / 61,685 / 59,414）。
- 自由/未知的分界在高处（z≈1.25 m 切片）是从 (x=−0.75, y=0.43) 到 (x=0.40, y=0.94) 的一条斜线（俯视约 25°），
  在进场高度是两段斜线（见上）；是视线边界/遮挡的形状。
- 容器碰撞网格与可视化网格在这一带都没有任何面片（x –0.2…0.4、z 0.8–1.0 切片里只有四周壁面），格子状态是
  unknown 而非 occupied。另外 +y 侧下部有斜面板：占据体在 z 0.53–0.79 m 到 y=0.615，hull 在地板层只到 y≈0.555、
  z≥0.89 m 才到 0.975，所以那一侧地板本来也只到 y≈0.6 m。
- 规划侧把 unknown 当阻塞是文档化的设计（`placement_prior/snapshot.py`：“Unknown active voxels stay blocked”）。

**发现 5：时间与额度**

prepare 620.7 s。地板阶段只持续了 2.3 s：这 2.3 s 里评估了 64 个候选（50 个过准入，全部被预筛拒），一个可派发
位置都没物化出来；调度器此时没有就绪位置，请求让位——事件标签是 `ACTUAL_LAYER_ALLOWANCE_EXHAUSTED`，但地板层
额度其实一个没用。之后 607.7 s 是叠放阶段，直到 `SLOTS_CAP`（槽位 32/32、原生 64/64 全部花在叠放层）；
地板位置在叠放阶段只被零星评估（合计 62 个）。计时：atlas 连接 127.3 s/116 次、候选 intern 118.2 s/64、
局部 PLACE 111.4 s/96、atlas IK 16.6 s/477。即约 4 分钟的原生检查和约 2 分钟的连接搜索花在顶板下注定抬不起来
的候选上；结束时还有 14 个得分更高、未尝试的位置（`priority_search_result.unfinished`）。

**与 5×carryon 成功运行的关系**：同样的 unknown 带和顶板约束应当都在（这次没有核对那两次运行的逐箱坐标）；
按尺寸推断，5 个 carryon（各 0.42×0.57）在近侧半区排得下，且只需叠两层，与这两个约束不矛盾。

**结论**：第 4 箱拿不到路线是三件事叠加——(1) 远侧半区从未被观测为自由，等于不可用；(2) 地板搜索只试了贴着
unknown 带的那一圈位置（全被拒）就让位给叠放层，池子里约 210 个空得下的地板位置从未被尝试；(3) 叠放层唯一
的落位是 3 层（0.85 m），而顶板下放不了 3 层。`SLOTS_CAP` 只是收口方式。

**未执行、供决策的方向**

1. 让初始观测/作业中的观测覆盖远侧半区（z 0.6 m 以上整片 unknown）；或决定 unknown 在某高度以上是否仍阻塞。
2. 叠放候选在消耗额度前先做顶板净空预检（支撑面高度 + 抬升 + 腕部余量 vs 顶板），这次的 96 个候选可以秒拒。
3. 地板阶段为什么在 2.3 s、62 个位置后就让位且不再回来：让位条件（标签与实际不符）、位置排序（贴 unknown 带的
   位置排在前面）和叠放全败后是否回到地板层，需要单独看；先验证左侧条带/窄带里的位置能否真的通过全链路。
4. 入场/出场抬升不对称（0.15 / 0.25 m）：出场抬升降到 0.15 m 可多出约 0.1 m 叠放高度，但仍不足以叠 3 层（0.85 m）。
5. 序列层面：large 箱被叠到 standard 上之后，后续箱子如果只能叠放就无解。

**证据位置**：`20261205/analysis/box4_route_search/`——`box4_route_search_digest.txt`（`digest.py` 一键复算）、
`box4_occupancy_and_headroom.png` + `box4_occupancy_layers.json`（逐层计数）+ `box4_ascii_views.txt`（同一组图的字符版，
`ascii_views.py` 生成）、`probe_rows.json`（744 个种子的
失败阶段与碰撞对）、`local_phase_queries.json`（169 次调用的请求要点）、`prefilter_all.json`、`states_all.npy`
（四次 prepare 的体素状态）、`lp_probe.cpp` + `build.sh` + `run_probe.sh` + `probe_all.sh`（探针）、`decode_lp.py`、
`prefilter_all.py`、`cells2.py`、`voxstates.py`、`figure.py`。
