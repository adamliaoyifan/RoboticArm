# Seed1 已完成首箱离线分析

唯一分析单元为 seed1 已完成首箱；冻结产品 `6ca6abfb7f59bf5ce2736a12f3e8851d3dbc7ddd`，completed digest `4979babb2614f2f667fe82bf3997c8fd0887ce41d177ad6831e4c2f2ab42f1d9`。结果仅描述这个已完成前缀，不评价后续箱、可靠性或物理容量上限。

## 直接观察

Prepare 请求、成功响应、Execute goal、Execute COMPLETE result，以及关闭为 COMPLETE 的执行 owner 中全部 61 条 CheckPrepared 请求，均绑定同一 completed digest；执行目标的候选 ID、request ID、名义尺寸和 WORLD settled-box pose 一致。执行目标采用 Execute goal；未将 admission 或尚未执行的候选作为已放置箱。

- candidate：`c032_026_f0_h1:c049_039_f1_h0:heading-0:0:1d0cae8d3e689cc6`。
- request：`observed-1795786007557151580`。
- WORLD 名义 settled-box centre：`[-1.7550016529354153, 0.8249981266593256, 0.6881881413015675]` m。
- 名义测量尺寸 WDH：`[0.7191222177770249, 0.47672964980151916, 0.3163762826031349]` m。
- 准备计划 map revision `133`，完成 map revision `1478`；它们分别属于准备和完成阶段，未混为同一快照。
- Execute goal 到 result 为 325.526494 s；driver Execute 阶段为 325.538176 s。此处的名义目标不等同于观察到的物理落箱位置。

所有以下实测耗时使用 host monotonic 秒。计划评分字段 `planned_motion_ns` 是计划轨迹时长，不是实测墙钟或仿真钟；未将其加入墙钟区间。

| 准备阶段口径 | 秒 |
|---|---:|
| driver Prepare 整段 | 581.535989 |
| driver 起点到请求记录 | 3.366043 |
| 请求记录到响应记录 | 578.147649 |
| 请求到首次已认证 incumbent 记录 | 538.834546 |
| driver 起点到首次已认证 incumbent 记录 | 542.200589 |
| 首证记录到搜索结束 | 38.372250 |
| 搜索结束到响应记录 | 0.940853 |
| 响应记录到 driver Prepare 结束 | 0.022296 |

共有 1 条 `certified_layout_score` 和 1 条 selector 记录。初次选择 1 次，后续 incumbent 替换 0 次，最终候选即首次已认证候选，first-to-final 评分字段没有改变。`incumbent_updates=1` 包含初次选择，不能解释为改选一次。

搜索结束原因为 `BRANCH_CAP`，`floor_search_incomplete=true`。额度消耗 slots=8/32、native=16/64、branches=32/32；请求预算1200 s，停止时改进截止时间还剩 289.712228 s。该停止没有证明空间已满或剩余候选不可行。

| timing 区间窗口 | 窗口秒 | 区间并集秒 | 原始时长和减并集（重叠）秒 | 未覆盖秒 |
|---|---:|---:|---:|---:|
| 完整请求 | 578.147649 | 577.827501 | 570.924902 | 0.320148 |
| 首证前 | 538.834546 | 538.654503 | 531.325525 | 0.180043 |
| 改进搜索 | 38.372250 | 38.372250 | 38.361950 | 0.000000 |
| 搜索后 | 0.940853 | 0.800748 | 1.237426 | 0.140105 |

并集先裁剪到窗口，再按起点排序并合并重叠区间。父/子区间不能相加；“重叠”是原始区间长度之和减并集，允许同一时刻被多个嵌套区间重复覆盖。“未覆盖”仅表示缺少该 timing 区间标签，不等同于空闲。

| stage 标签 | 区间记录数 | 请求内并集秒 | 首证前并集秒 | 改进搜索并集秒 |
|---|---:|---:|---:|---:|
| `root/whole_preparation` | 1 | 575.077018 | 535.918681 | 38.372250 |
| `native_planner/carry_connection` | 32 | 527.789004 | 496.372026 | 31.416978 |
| `candidate_preparation/candidate_scenes` | 16 | 20.951877 | 16.763018 | 4.188859 |
| `native_planner/local_paths` | 16 | 5.823794 | 4.711025 | 1.112769 |
| `candidate_preparation/atlas_augmentation` | 16 | 4.828402 | 3.786751 | 1.041651 |
| `native_planner/whole_chain_certification` | 3 | 4.632107 | 4.632107 | 0.000000 |
| `candidate_preparation/candidate_prefilter` | 16 | 1.810938 | 1.489695 | 0.321243 |
| `native_planner/align_connection` | 16 | 1.797522 | 1.529780 | 0.267742 |
| `root/placement_candidates` | 1 | 1.462301 | 1.462301 | 0.000000 |

此表各 stage 仍可能嵌套，不能将各行相加。区间 outcome=`completed` 是函数返回记录，不等于候选通过或服务成功；例如 whole-chain certification 有3次调用，但 certified-layout 只有1条记录。

## Prefilter、候选和服务计数

两层 prefilter 使用相同的16个 request ID。每层16条记录均为 `NO_PROVEN_TARGET_COLLISION`，没有碰撞记录；每条 `checked_boxes=431`，`deferred_objects=1`。外层 prefilter `native_submitted=false` 16次；内层 local solve prefilter `native_submitted=true` 16次。trace 的 candidate-prefilter rejected=0、deferred=0。

| 口径 | 数值 |
|---|---:|
| 外层 candidate-prefilter 检查次数 | 16 |
| 内层 local solve prefilter 检查次数 | 16 |
| 两层共有的 request ID | 16 |
| charged native 额度 / scheduled candidates / local-path attempts | 16 / 16 / 16 |
| 额度中的 branch 消耗 | 32 |
| candidate accounting 已尝试位置 / 全部位置 | 27 / 1997 |
| candidate accounting 已尝试姿态 / 全部姿态 | 34 / 6222 |
| candidate accounting branch records | 45 |

45条 branch accounting 包含28条 admission_refused、15条 native_candidate、1条 adopted、1条 admitted_not_materialized；它与额度32条 branches、16条 native local attempts 是不同口径。

外层 prefilter 算法内部的区间并集为0.275841 s，内层为0.286106 s；trace 中整个 `candidate_preparation/candidate_prefilter` 阶段为1.810938 s。它们的起止位置不同，不能用算法内部时长代替整个调用阶段。

| native 服务种类 | 请求 | 响应 | terminal 元数据 |
|---|---:|---:|---:|
| local | 16 | 16 | 16 |
| connection | 176 | 176 | 0 |
| aperture_ik | 2658 | 2658 | 2658 |
| atlas_ik | 76 | 76 | 76 |
| certification | 3 | 3 | 3 |

这五类服务合计 2929 次请求和同数响应，不等于 native 额度消耗。connection 未记录 terminal 元数据，已记录176条响应；响应边界的 `outstanding_rpc_at_response=[]`。aperture trace 标签数也不能替代 journal 服务数。

## 源码确立的解释

`interpretation_sources/` 为与冻结 bundle 哈希一致的只读源码副本，哈希列在 `interpretation_sources.json`。

- `endpoints.py`：外层 `prefilter()` 不提交 RPC；其 `native_submitted=false` 并非“候选被拒绝”。`solve()` 会对当次输入再次检查，随后记录 `native_submitted=true` 并提交 local RPC。因此这里观察到的是16个候选各经过两层检查。
- `target_geometry_prefilter.py`：只对支持的 BOX 原语作单向碰撞拒绝证明；无法解释的对象/几何留给 native。`deferred_objects` 是未被此证明覆盖的对象计数，不是 deferred candidate 数；`NO_PROVEN_TARGET_COLLISION` 不是全场景无碰撞或 IK 证书。这里没有归档其具体对象身份，不能认定那1个对象就是某个指定 mesh。
- `search_schedule.py`：首次认证后建立改进截止时间；本次终止由已记录的 BRANCH_CAP 及额度用尽支持。

## 推断与限制

本次请求耗时主要落在首证前，且 `carry_connection` 标签覆盖了其中496.372026 s；这是下一轮离线定位可优先检查的范围。现有区间不能继续区分该范围内 CPU、IK、等待和调度消耗，不能直接归因于某个算法，也不构成改动建议或在线反馈。

本箱没有 prefilter 拒绝样本，因此无法估计拒绝路径效果、误拒率或因果提速；也没有改选样本，无法评价选择器替换质量。已完成一个固定样本不能建立可靠性或物理容量上限，未尝试的位置不能判为不可达。本报告不比较旧版、不读取未来箱、不重评分、不调用 native/ROS/sim。

## 复算和留存

主结果为 `result_v2.json`。`result.json` 和 `attempt_01.json` 保留初版运行；v2仅澄清计划轨迹时长与实测时钟的说明，并记录更新后的分析脚本哈希，实测数字不变。

```bash
bash docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/analysis_seed1_prefix/reproduce.sh reproduced_check.json attempt_check.json
```

命令只在冻结安装环境加载消息类型并离线反序列化，不创建节点。输出文件必须不存在，失败会保留独立 attempt JSON、输入SHA和异常栈，不覆盖历史尝试。离线运行需该冻结安装中的消息序列化库；计算本身只读取本目录快照，不再读取活动 driver/journal。

`capture_inputs.py` 是一次性采集程序，不是复算入口。它从driver只保留首箱4条准备/执行记录和关闭cycle，从journal在首个 `prepare_response` 行停止；未读取后续payload或sequence generator。`capture.json` 给出原始来源、截取规则和每份本地快照SHA。归档中的目标WORLD pose为已执行目标；未使用GT。

3项区间并集控制、3项Execute身份负例、每类服务请求/响应计数及 native额度一致性检查均通过。独立复算结果及最终文件校验见 `verification.json`、`manifest.json` 和 `manifest.sha256`。正式角色注记草稿为 `ROLE_NOTE_DRAFT.md`，由父代理整合；未提交git或修改共享index。
