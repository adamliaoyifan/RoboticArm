# 2026-11-10 -- ULD upper-layer contact manipulation feasibility

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

用户调研：ULD 接近满载时，将箱体翻转换面，先局部搭在已有上层支撑面，再用机械臂推入；无触觉传感器，有 camera 和 lidar，机器人形态不限。结论为值得开展受控原型，但公开资料未证明与该动作、满载几何和传感约束完全一致的商业成熟度。这里的难度判断是工程推断，不是实测可行性或成功率结论。未启动仿真、未修改产品代码、未发出跨 agent 调度。

## Scope and assumptions

- 2026-11-10 在线检索，使用论文、研究机构和厂商一手资料。
- 箱体暂按可翻转的长方体处理。用户随后确认角度不限，只要能进入上层；无需强制完成 90 度或 180 度翻转，可优化场外换面或小角度倾斜入位。
- 触觉阵列、腕部六维力传感器、机器人原生关节电流或力矩反馈是不同能力。用户确认原生反馈暂不确定，要求分别评估。
- 支撑面可能为既有货物顶面，不能等同于固定刚性货架。
- 未获得尺寸、重量、摩擦、箱体刚度、允许推力、实际间隙、目标节拍和失败率要求，不能给出开发工期或现场可靠性承诺。

## Findings

1. 动作可分为场外换面、接近上层、局部搭接且维持承重、载荷转移、受约束滑动、释放与回撤、感知复核。每一段的几何和接触条件需要单独成立。最终位置放得下不能证明过程中有可行路径。
2. 空间不足时应优先在 ULD 外完成翻转。固定轴平面内旋转的矩形，其竖向包络为 `a*abs(sin(theta)) + b*abs(cos(theta))`；60 cm 与 40 cm 截面在完整 90 度转动中的最大竖向跨度约为 72 cm。此例只是几何说明，不是当前 ULD 参数。
3. 局部搭接并不意味着可释放。静态、无抓持的重力支撑要求重心投影落入有效支撑区域的凸包；载荷分布未知、推动引入力矩或支撑可移动时还需额外约束。不能以任意固定覆盖比例代替判定。
4. Camera 和 lidar 提供可见几何，不能直接测量被遮挡的接触受力。目标不动可能由正常静摩擦、卡边、下层移动或箱体变形引起；仅靠可见位姿未必可区分。
5. 无触觉阵列但允许原生力矩反馈：结合视觉、经标定的碰撞/外力估计及柔顺控制，可作为首选原型路线。电流并非精确接触力，受重力、摩擦和传动影响。
6. 严格仅视觉与 lidar：规则、刚性、可视且宽容的场景可探索，依靠被动柔顺、机械限力及短步推动降低依赖；不能据此承诺满载未知货物的稳定生产运行。视线丢失或无进展时应停下、回退、重新观测；若没有可观测的受力通道，不能假设软件已经检测到过力。
7. 硬件不限时优先比较单臂加薄托板/推板、吸盘加侧推工具、升降或伸缩输送平台；双臂可分担承重但会增加体积、协同和退出约束。人形并非该需求的必需条件。托板也必须有可行的退出路径和足够承载刚度。
8. 下层货物可能先滑动、压瘪或倾覆；推入策略要同时观察目标与支撑层。抓持面和推力作用高度也会影响滑动与倾覆竞争。

## Public precedents and transfer limits

| Source | Directly supported observation | Transfer limit |
|---|---|---|
| Shome et al., Tight Robot Packing in the Real World, 2019, revised 2021 | Single arm, RGB-D, compliant suction tool; toppling, push-to-place and corrective packing; real robot demonstrations | Open-bin geometry with object models and arranged cameras; toppling occurs in pick scene, not a demonstrated loaded ULD upper-layer insertion. The arm is a KUKA iiwa; the paper's minimal external sensor claim must not be read as proof of absence of all intrinsic robot feedback. |
| Robotic Shelf Replenishment by Combining Non-Prehensile Object Manipulation with Simple Grasping, Humanoids 2025 | Bimanual setup combining simple gripping and a printed tool with nonprehensile manipulation, laboratory tight shelf placement | Abstract establishes laboratory feasibility, not full ULD operation or compliance with strict vision-only sensing. |
| Vanderlande BAGLOAD, current official product page | Robotic loading into baggage containers, dedicated gripper, 3D bag assessment, live vision feedback for stacking | Public page does not establish this exact flip/partial-support/push sequence, total sensor inventory or no-force operation. Manufacturer maturity claims are not independent validation. |
| DLR, Manipulation Pipeline for Robotic Tight Packaging Using Variable Stiffness, 2024 | Public abstract describes passive compliance, variable stiffness hybrid gripper, real and simulated tight packing/stacking | Full thesis restricted to DLR; only abstract reviewed. It supports compliance as a research direction, not a quantified ULD performance claim. |

## Current workspace implications

- Inspection base: `c7039905cd9c186f27904a975ba93762ec5a49fe`; workspace already dirty, including placement solver and related tests. Findings describe the inspected working tree, not a clean certified revision.
- `placement_solver.py` describes horizontal, axis-aligned footprint classes with yaw selection; `placement.md` specifies measured support and collision-free swept-payload paths. This does not establish pitch/roll reorientation or transient partial support execution.
- An eventual implementation needs explicit contact-mode ownership, allowed contact pairs, support/load transitions and bounded recovery; do not globally disable collision checking to permit pushing.
- Geometry and occupancy must remain measured as required by `real_scenario.md`. No product contract changes are approved or dispatched by this advisory note.

## Prototype recommendation

Start with one rigid box on one fixed, measured support plane, reorienting outside the aperture. Establish geometry, tool clearance and recoverable partial support before adding sliding. Then add a top constraint, followed by movable real-carton support. Evaluate allowed proprioceptive feedback and strict visual-only control separately. This is a research progression, not a dispatch-ready acceptance plan.

Any subsequent experiment must first define the weight/size/friction/clearance matrix, repetitions and thresholds. Useful measurements are full-sequence completion, release stability, peak push force when measurable, support displacement, carton damage, intervention and time. Force remains `not_evaluated` when no instrumentation measures it. Record failures by stage under `docs/status/evidence/` and follow debug-evidence and sim lifecycle rules before runs.

## Sources

- https://arxiv.org/html/1903.00984v2
- https://robotpacking.org/ (project search result includes pipeline and video section; direct page fetch timed out)
- https://ieeexplore.ieee.org/abstract/document/11203187 (indexed publisher abstract; direct fetch rejected)
- https://www.vanderlande.com/systems/make-up/bagload/
- https://elib.dlr.de/203572/

## Ceiling-constrained clarification -- 2026-11-10T11:51:00+08:00

用户纠正关键场景：ULD 有 ceiling；当前 panel 朝下、吸住箱顶，导致最上层空间被 panel 和机械臂占用。设想在外部将箱体与工具调整为 panel 朝上、从下方托住箱子；先送入部分箱体，待其能独立留在支撑面，再脱离并换到后面推入。此前将其概括为普通上层放置遗漏了这一主约束；以上原型建议中“之后才加顶部限制”的顺序不再适用。后续原型从第一步就应包含 ceiling 和下方支撑体。

这是从工具支撑到环境支撑再到后侧推动的交接。倒置工具可以移走箱顶的工具占高，但不能据此断言当前硬件可执行：如果上层平面下方已填满货物，工具在箱底前进时会先撞支撑体侧面。必须存在箱体已经稳定而工具仍未撞上的共同插入深度区间，并存在脱附、下移、退回和转到后侧的连续无碰撞路径。

用固定平面、水平刚性箱体、纯直线插入的保守二维模型说明：支撑前缘为 `x=0`，箱体前缘插入深度为 `d`，重心距箱前缘为 `c`，吸附中心距箱前缘为 `b`，工具在吸附中心前方的投影长度为 `r`。工具若必须全部留在支撑边缘外，且稳定与碰撞余量分别为 `s`、`m`，则交接至少要求 `c+s <= d <= b-r-m`。这不是完整三维充分条件；实际要检查 panel、手腕、传感器、手臂、支撑和 ceiling 的全路径包络。

- 均匀箱体有 `c=L/2`；恰好一半插入处于倾覆临界，不能视为有裕量的交接状态。未知内部重量分布会改变门槛。
- 居中底吸通常有 `b≈c`，正的工具前向包络会使上述区间为空。仅增加规划能力或增加受力传感不能解决几何不可行。
- 偏向箱体外侧后端的吸附/托举位置能增大 `b`，可能产生交接区间，但需验证搬运、翻转时的抗剥离力矩和额定承载。
- 示例仅用于说明：均匀箱长 60 cm，工具向吸附点前方伸 10 cm，居中吸附允许插入至多约 20 cm，却需超过约 30 cm 才有稳定裕量。若吸附点距箱前缘 45 cm，名义上限约为 35 cm，才可能存在交接窗口；这些不是现有实物尺寸。
- 若当前工具没有窗口，比较偏置/悬臂结构、可撤回薄托板、外部辅助支撑或直接后侧吸附/推动。薄托板仍需解决其厚度、承载和退出间隙，不能默认能从箱底抽走。
- 先验证几何与稳定性，再比较视觉-only 与允许原生力矩反馈的推入控制。相机/lidar 不能直接证实未知箱内重心或接触反力。

本次补充仅作静态机制分析。读取 `suction_panel_mount.urdf.xacro` 和传感器架构确认吸附面、固定结构及完整碰撞包络要求；未计算当前 CAD 的实际插入上限，未运行仿真，未声称原工具已可行。

## Pointers

- `docs/architecture/placement.md`
- `docs/architecture/real_scenario.md`
- `src/luggage_packing/luggage_packing/placement_solver.py`
- `src/luggage_description/urdf/suction_panel_mount.urdf.xacro`
- `docs/architecture/eef_sensor_frames.md`
- `c7039905cd9c186f27904a975ba93762ec5a49fe`

## Repository sufficiency inspection -- 2026-11-10 15:21 +08:00

用户询问现有 repo 的箱体、panel、机械臂文件是否足以开展上述判断。答复：静态资产足够启动离线几何/IK/路径分析；现有动作与接触模型不能直接完成或认证该任务。此结论不等于已证明当前机械结构存在完整可行路径。

直接检查与计算：

- `src/luggage_description/config/scene_tf.yaml` 引用 `box_catalog.yaml.example`，因此 example 后缀不表示该表未使用。默认 catalog 的 carryon/standard/large 分别为 0.55×0.40×0.25、0.70×0.45×0.28、0.80×0.50×0.32 m；另有 inch 行及连续采样范围。
- 同一 scene 文件定义 floor_z=0.53、ceiling_z=2.01 m（container_link 坐标，内部净高 1.48 m）、开口、斜切面、机器人及容器相对位姿。部署配置另有变体，正式运行必须固定具体 profile。
- panel STL 源文件实际位于 `src/luggage_gazebo/models/suction_panel/collision/p01.stl` 至 `p05.stl`；CMake 将它们安装到 luggage_description 的 meshes 路径。首次读取 src/luggage_description/meshes 未找到文件，沿 CMake 定位后成功计算，未进行仿真。
- 逐三角形读取五个二进制 STL，以 URDF 的 mesh origin 和 suction_contact_frame 变换计算包络：接触坐标系 min=(-0.09,-0.09,-0.286)、max=(0.09,0.09,-0.003) m，实体包络为 0.18×0.18×0.283 m。此值排除传感器、adapter、手腕和机械臂；不能作为整套末端包络。
- `suction_contact_model.yaml` 使用 0.18×0.18 m 保守接触区域和 0.015 m 边界余量，文件明确说明它不是实测密封圈几何。
- `src/elfin_description/urdf/S20.urdf.xacro`、S20 mesh、MoveIt kinematics/joint limits，以及 `elfin_s20_with_camera.urdf.xacro` 的装配链可供完整运动学/碰撞分析。

现成软件的明确限制：

1. inspected `s20_container_collision_aware.yaml` 标注 `tool_down_reference: container_negative_z`、`tool_down_tolerance: 0.0`，且该不带 payload 后缀的 atlas 为 payload.enabled=false；其结果不能证明朝上携箱可达。
2. `vacuum_gate.py:evaluate` 使用 `top_face_contact_ok`，按朝下角度判断；默认 `max_suction_tilt_deg=5.0`。该 attach gate 没有提供朝上底吸的语义；并非仅把限制调到 180 度就能完成载荷交接。
3. `gazebo_urdf_utils.py:gazebo_urdf_from_robot_description` 移除 suction_panel 和 mid360_mount_frame 的物理碰撞。MoveIt 仍保留几何，但不能把当前 Gazebo 中 panel 穿过物体或不能推动物体的行为当作真实交接证据。启用接触前还需要与当前位置驱动方式一致的模型，不能盲目打开 CAD 碰撞。
4. 真实重量分布、接触摩擦和底吸抗剥离能力尚未实测；catalog mass 和 vacuum_hardware commissioning defaults 不能作为实际货物已知物理量。近满载支撑高度、边缘及形状需要明确场景快照或声明的参数扫描。

产物：`docs/status/evidence/uld_upper_layer_feasibility/20261110_geometry_inventory/panel_bounds.json`，记录 STL hashes、变换、包络、Python、revision、dirty count 和 not_evaluated 的运动可行性。该记录是资产核查，不是运动/接触验收；未运行 IK、路径搜索或 Gazebo。产品代码未修改。
