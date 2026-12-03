# 可切换 placement policy：实现与验证

基线 f9370ad9，分支 `feat/placement-policy-priority-20261203`。
工作区 `build/agent-worktrees/placement-policy-priority-20261203`。
默认仍为 legacy，没有修改已运行的仿真/硬件进程，没有推送或合入master。

## 开关

在使用此次安装的现有 canonical/batched 启动命令末尾添加一个参数：

```text
operation_placement_policy:=priority
```

切回旧策略：

```text
operation_placement_policy:=legacy
```

仿真 sim_world、hardware_packing/hardware_pick 共用此开关。准备节点参数名
为 `placement_policy`。离线 preparation_backend_replay.py 使用
`--placement-policy priority` 或 `--placement-policy legacy`。

这是启动时配置，需要重启对应准备链；不会热切换当前请求。
与 search_mode（搜索组织）和 pipeline_mode（缓存/预取）分开。
priority 只支持 canonical/batched；其他组合明确拒绝，不隐式改变几何合同。
当前生产 canonical 配置只需切换上述一个标志。旧 f9370ad9 安装不包含此功能。

## 行为

1. 同一分数字段表用于批内排序和完整认证后的比较：地板、一个原生格的深度档、
   两条不平行边界的角点锚定、可避免夹缝、当前箱不可利用残余面积、碎片、外扩、
   支撑高度；认证轨迹时长和稳定身份只破最后同分。
2. 深度档由当前地图分辨率决定，落点坐标不量化。角点是在几何/边距退让后的
   两条不平行边界附近（一格内），不是把安全边距强制压成零。
3. 四面分别记录名义距离、边界来源、所需几何间距、5cm目标是否达到、几何限制
   和可避免的超额间隙。代价为超过 max(5cm,所需间距) 的部分；不可避免的包络
   膨胀不能伪装成排序能消除的损失。大于等于当前箱短边的开放区域不计坏缝。
4. 残余面积由所有允许水平姿态下可容纳当前名义箱足迹的格子并集计算；未被覆盖
   的已知自由格才计损失。它不是未来来箱或三维可达性的证明。
5. 添加名义 EMS 边界角点，同时保留原有安全偏移提案。所有提案继续经过同一套
   支撑重算、包络/体积、全臂、退让和完整认证。没有降低安全阈值。
6. 首证保留；只在首次证书时设置一次“剩余请求时间的一半”的改进窗口。
   更差证书不能替换 incumbent；认证失败仍保留已有证书；取消不返回执行方案。
7. 暂停的候选 cursor 在20/40秒访问间恢复，不重新收取位置/native名额。
   整额调用放不进当前访问就延期；全局剩余不足或工作额度超过40秒时明确报告，
   不重复派发短调用；恢复后的完整访问仍无工作推进时记录
   NO_PROGRESS_WITH_FULL_VISIT并保留未完成诊断，避免管理开销空转。Atlas提示在新策略下受访问和全局整额账本约束，避免旧1秒
   refinement窗永远装不下5秒连接。阶段额度、层级配额、状态检查上限未提高。
8. 认证保留原有预留。结束回执列出 incumbent、未尝试/未完成位置及其是否更优、
   未获额度工作和停止原因。流结束、SLOTS_CAP、预算不足均不解释为装满。

新增诊断：`placement_policy_score`、`position_work_deferred`、
`improvement_window`、`priority_search_result`、`priority_time_ledger`、
`atlas_refinement_policy`。完整合法性仍由现有认证器和最终当前身份复核授予。

## 验证与限制

证据位于主工作区 `docs/status/evidence/placement_priority/20261203/`，不进git。

- build08 安装构建通过，构建期间源码未变；install08 的375项来源/字节检查通过。
- regression08：165项通过，包含旧策略回归、开关校验、批次与最终评分一致、
  深度/角点排序、残余足迹覆盖、游标恢复与不重复扣额、保留首证、取消、额度拒绝。
- native03：1个原生IK/连接/六腿完整认证控制通过，模式为priority；它是控制夹具，
  不是实际五箱工作负载。该控制验证求解/认证链，几何评分另由完整准备行为控制覆盖。
- regression01的旧参数表预期、regression02/03发现的NumPy数值JSON记录错误均保留；
  修正并重建后通过。没有用重跑选择容量好结果。
- 没有重新跑 capacity02/03 或五箱闭环；装入数量、真实间隙、准备/周期提速均为
  not_evaluated。本提交证明实现和有限控制，不证明容量改善或可靠性提高。
- 批次生成有界，因此输出是已发现证书中的最好方案，不是全空间最优。
  不可利用面积、窄缝分类和一格深度/锚点容差均是明确的布局启发式。

## 代码入口

- `joint_operation/priority_placement.py`：分层评分、四面诊断与足迹并集。
- `joint_operation/search_configuration.py`：开关校验与配置身份。
- `joint_operation/preparation.py`：统一分数接入。
- `joint_operation/batched_planner.py`：incumbent、延期游标及时间账。
- `joint_operation/placement_frontier.py`：名义EMS锚点提案。
- `docs/architecture/placement.md`：新旧策略合同与边界。
