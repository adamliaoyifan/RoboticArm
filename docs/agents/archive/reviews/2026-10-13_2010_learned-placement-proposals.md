# 2026-10-13 -- Learned placement trajectory proposals

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

研究建议，不是执行计划或派发。学习离线搜索得到的多模态轨迹，在线生成 Top-K 候选，
适合固定硬件与重复装箱任务的搜索加速。第一代推荐 proposal + refinement + certification，
不直接输出不经验证的电机命令，也不通过学习替代地图确认、碰撞模型或执行交接合同。
本次没有改产品代码、启动仿真、训练模型或派发第二项任务。

输入不能只有尺寸与 occupancy：还需 q/dq、安装 TF、容器与外部障碍、附着 T_tcp_box、
目标位姿/允许区域、载荷状态、观测 unknown/confidence 与必要的误差模型。
固定机器人可以把 URDF 编译进系统而非每次输入网络，但数据版本必须绑定该模型。
已抓取阶段附着不能被模型重新选择；抓取前的 pick/grasp 联合决策属于上层。

推荐先固定合规的几何候选，学给定目标的带载进入与卸载退出关节路径或稀疏控制点；
路径修正、时间参数化后完整验证，包括插值段、自碰撞、手臂/载荷对环境、限位、速度加速度、
奇异性及释放后箱体作为障碍。输出几何路径与经过时间参数化的轨迹要区分。
释放是离散阶段切换；退路不能仅通过把进路倒放来保证。起点/终点必须连续连接现有 transit/return。

专家数据可由较大离线预算的多种规划器/多种通道生成，不能只复制当前固定 portal 的成功子集。
先在运动学与碰撞引擎生成，少量完整仿真验证执行；不必每个搜索样本运行 Gazebo。
候选执行器模型尚不是真实载荷动力学，不用仿真成功标签宣称实机承载可靠。
保存正例及失败阶段；搜索超时是未解，不能直接作为物理不可行负例。
训练输入必须与上线的噪声/遮挡/unknown 语义一致，专家可用真值标签，但不把真值输入渗入上线。

比较同一冻结请求上的原规划器、检索旧轨迹+修正、GPU 并行规划、学习 proposal+相同验证器。
Top-K 必须含路径/分支多样性，模型 likelihood 不是路线质量；评分在硬门通过之后。
K=1/4/8/16 是候选消融矩阵，不是已授权预算；总延迟包括生成、修正、碰撞、认证和时间参数化。
报告 Top-K 至少一条完整认证成功率、原始/修正后有效率、耗时 P50/P95、回退比例、
安全裕度和最终执行箱数；按场景/装箱序列拆分测试，不把同一轨迹相邻帧分到训练与测试。
容量策略与轨迹策略分开评估，单步快不等于长期箱数高。

当前 G1 只证明 portal 目标被 -27 拒绝，原因未明；不能据此宣判传统规划不可用。
正确场景/有效性检查仍是教师和学生共同需要的底座，但无需先把全部 packing 问题解决才做离线原型。
第一步可比较可信的代表性冻结任务上是否能生成有效且多样的专家轨迹，再决定是否投入训练。
若 GPU/检索基线已经满足需求，学习不是必须；若 teacher 无正例，单纯模仿不能补足未搜索路径。

## Sources

- Motion Policy Networks：仿真专家轨迹到点云条件运动策略；代码含专家数据生成。
  https://mpinets.github.io/
  https://github.com/NVlabs/motion-policy-networks
- Diffusion Policy：多模态动作序列与滚动时域执行；不是本项目开箱即用的装箱/安全保证。
  https://diffusion-policy.cs.columbia.edu/
- cuRobo：多种子并行轨迹优化与图规划，可作 teacher 或不训练的对照；文献性能不能迁移作本项目承诺。
  https://curobo.org/research/research.html
  https://nvlabs.github.io/curobo/latest/api/curobo.motion_planner.html

## Pointers

- `docs/agents/reviews/2026-10-13_1914_baseline-g1-evidence-closeout.md`
- `docs/plans/container_capacity_joint_planning.md`
- `docs/plans/master_pack_baseline_seed_chain_recovery.md`

## Follow-up: Simulator Choice and Event-driven Planning (20:15)

建议先把结构化场景、状态、附着、目标和独立验证器做成离线任务，不先搬整套 ROS。
静态无接触路径搜索不必运行物理时钟；可先以 cuRobo/现有几何引擎生成并验证候选。
若后续主要训练 RGBD/遮挡感知、批量场景随机化和完整交互，倾向 Isaac Sim + Isaac Lab。
若主要研究结构化 occupancy 条件策略、关节跟踪、接触/释放，MuJoCo 可作较精简原型。
MuJoCo 也有 GPU 后端，不能简单作 CPU/GPU 二分；MJX 后端与复杂网格需单独基准测试。
迁移必须保留七面容器空腔、关节坐标/限位、工具 TF、载荷附着语义；视觉网格和碰撞表示
分开验收，不能让凸包填满容器。静态刚性附着路径数据与动态载荷/释放验证是不同保真等级。
更换仿真不会自动解释 G1 的无效 portal 目标，也不保证更快或更接近实机。

事件驱动分三级：map belief update、trajectory revalidation/replanning、placement reselection。
已确认的静态占用不因时间或暂时遮挡自动删除；unknown 不变 free。新的观测不必导致换点。
变化与落点支撑和剩余路径无关则复用；路径受影响而落点合法则只重规划路径；落点/支撑失效
才换目标。附着偏移、异常跟踪/接触、外界闯入、TF 漂移也可使路线失效，并非只有放箱事件。
相关未知空间需要观测或保守余量，不等同于每帧都要全局重规划。
执行始终反馈跟踪、吸附与异常监控；变化危及当前动作时受控停止，不能瞬间跳到新路线。
释放后的名义障碍切换和 retreat 应预先规划，occupancy pending 阻止下一次装箱授权，
不应机械地阻断用于退出和确认的已验证必要动作；发现实际落位偏离时再处理失配。

参考官方资料：
- https://isaac-sim.github.io/IsaacLab/main/index.html
- https://mujoco.readthedocs.io/en/stable/overview.html
- https://mujoco.readthedocs.io/en/3.7.0/mjx.html

以上为选型与架构讨论，没有迁移、训练或新的实验派发。

## Follow-up: Research Novelty Assessment (2026-10-13)

定向文献检索后的判断：离线专家搜索、模仿学习/扩散生成 Top-K、在线验证这一配方
本身不足以主张方法创新。更换到 Isaac Lab/MuJoCo 或采用事件触发重规划也不是独立贡献。
本次不是系统综述，不主张任何方向为首次，也不保证会议或期刊录用。

最近邻工作：
- Motion Planning Diffusion 已学习成功轨迹分布，按任务条件采样运动规划先验。
  https://arxiv.org/abs/2308.01557
- Diffusion-CCSP (CoRL 2023) 已有约束组合、抓取与放置变量、机器人装箱和 TAMP；
  项目演示的执行轨迹由 RRT 规划，不能描述为它直接生成全部关节轨迹。
  https://diffusion-ccsp.github.io/
- STEP 的作者页面注明 ICRA 2026 接收，已研究装箱密度与操作时间权衡。
  https://arxiv.org/abs/2603.07800
- SDPP 是 2026-08 预印本，已研究放置候选可达筛选及未来可访问空间保留。
  https://arxiv.org/abs/2608.16741

建议只选一条主线：面向狭窄容器的阶段耦合生成规划，联合抓取关系、落点、带箱进入、
释放后的无载退出。候选方法需提出可辨认的新耦合表示、采样或约束修正机制，而非仅增加
退路标签或损失权重。检验假设是同等在线总预算和同一验证器下，能提高完整操作成功率及
最终实际可执行装箱容量，而不只是生成更快或空容器里端点可达。未来箱的便利性可以是
评价/后续扩展，不建议第一篇同时承担硬件 TF 优化、感知、动力学与长期策略全部创新。

必要对照包括正常工作的经典规划、GPU 多种子规划、轨迹检索修正、普通生成器加相同
验证器及最接近的联合约束方法。当前 G1 的无效 portal 故障不能作为传统规划劣势证据。
统计含生成、修正、认证与时间参数化的端到端 P50/P95，原始和修正后有效率、Top-K
完整路线成功率、实际装箱数/体积和安全余量；失败不从耗时/成功率分母剔除。
测试按未见布局、箱型/尺寸和装箱序列隔离；同预算比较多样分支和重复近似路径，报告
训练随机种子与测试任务不确定性。声明学习价值必须胜过检索/无学习搜索对照。

ICRA/IROS/RA-L 可作为有明确方法贡献和充分机器人验证后的目标；CoRL 更需学习方法
及泛化贡献；T-RO/T-ASE 需要更成熟且深入的研究。此为选题判断，不是投稿门槛或录用预测。
先做最小离线对照检验耦合是否确为瓶颈，再决定是否训练和迁移仿真。本次没有新增实验授权。
