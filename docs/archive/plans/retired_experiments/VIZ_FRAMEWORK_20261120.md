# 装箱算法可视化框架 — 设计与实施计划（辩论共识版，2026-11-20）

状态：**设计定稿，未开发**。本文是唯一权威计划；实施须经用户单独授权。

## 1. 背景与目标

放置搜索（ComputePlacement → /joint_operation/prepare）是全链路中唯一"只有文件、
没有 live 出口"的环节：候选（含 score/cost 全字段）、拒绝原因、准入包络、atlas
查询、native 局部分支、认证计划全部只存在于 trace_json、CDR journal、admission
replay store。历史证据表明这正是调试痛点的集中地：

- 六个图族被离线重绘 **200+ 次**（准入拒绝图、最终布局、释放包络、逐箱诊断、
  走廊剖面、相机时刻证据）；
- 30+ bug / 8 个多代际战役收敛出六大根因：**同名异义**（90° 包络翻转=朝向未落盘）、
  **判官无事实可通过**、**单侧可见性**（服务端 trace 缺失→2 个永久 unknown 判决）、
  **失败证据丢失**（512MiB 环覆写前置窗；bag 时长≠逐话题覆盖）、**身份未绑定**、
  **搜索策略钟摆**（g2 深带饿死 600 次 / g3 配额欠采样 8 slot）；
- 9 次"图先错后改"（蝴蝶结角点、chamfer 三轮数字修正、整面墙画成门…）→ 可视化
  自身必须带自检。

目标：建立一等可视化（3D 资产 + 算法中间结果 + cost 面板 + 轨迹 + 回灌），live 与
回灌双轨，同时不触碰冻结纪律、零新增 ROS IDL、不污染验收合同。

## 2. 共识方法论

14 个 agent 三阶段辩论收束：4 个关键决策 ×（正方 vs 反方）→ 每决策 1 名裁决者 →
架构师起草 → 红队攻击（8 项攻击全部采纳修正，其中 2 项经源码验证推翻草案细节）。
辩论全文：workflow wf_1a85f2d9-a65（journal 在 session 目录）。

## 3. 四项裁决

| 决策 | 裁决 | 核心依据 |
|---|---|---|
| **D1 实时出口** | **Sidecar 尾随证据文件，独占全部新话题面**；进程内 tap 仅作"定价例外"（须证明数据永不可能落盘才允许，且需冻结周期定价） | 源码验证：候选事件在搜索循环内**逐事件 OS-flush**（runtime.py:134-153 逐记录重写 manifest；admission_replay.py:94-113 逐候选 append）→ 尾延迟=轮询粒度（亚秒），非 30-300s。同一事件两条出口（journal vs topic）=90°翻转类根因的温床。GIL 事故（6.5s 统计饿死租约心跳）证明进程内插桩有真实观察者效应。Sidecar 死亡="没有画面"，产品与证据无恙 |
| **D2 回灌源** | **A'：事后复制转码 sqlite→MCAP**（原件永不动、派生可删可再生、sidecar 记源哈希+转换器版本；判据只引原件哈希） | 可索引跳转（chunk+summary）；sqlite 直读无覆盖预检、无随机访问，架构性劣势而非速度 |
| **D3 前端与契约** | **Foxglove Studio 主 + ROS 消息契约（仅既有类型）**：MarkerArray/CompressedImage/PointCloud2 + std_msgs/String 载版本化 JSON 事件；RViz2/PlotJuggler 免费副线；Rerun 仅离线派生消费者 | foxglove_bridge CDR 直传（比 rosbridge JSON 高效 5-20×）、MCAP 回放、布局入库；零新 IDL |
| **D4 分离深度** | **统一证据类读取器**（单一 schema 绑定+单一解码路径）× 双源适配器（live-tail 前向 only / replay-seek），**有损墙设在发布层**（解码层必须接受一切已知 schema；超预算证据族=限流/聚合发布+响亮告警，绝不双向静默排除） | 11/11 历史平行表达全部漂移——分离的代价落在漂移轴，而漂移正是六大根因之首 |

**元原则**："文件是记录本体；话题只是派生视图。" 一个出口（既有 evidence writer）、
一个读取器、一个契约、一个前端族；证据类与传感器类之间一道有损墙。全部新组件 =
进程外 sidecar、param 门控默认关、资源受限（nice/cgroup），故障模式="没有画面"。

## 4. 总体架构与数据流

```
L0 工件层（不变、权威）：CDR journal（逐记录 gzip+sha256 manifest）、admission
   replay store、preparation_search_evidence、driver .cdr、sqlite sensor bags。
   判据与判官只绑这些哈希——永不绑 sidecar 话题。
L1 统一证据类读取器：单绑定+纯解码（bytes→类型化事件，frame/朝向/单位约定固定
   一次）；源适配器 live-tail / replay-seek。未知 schema → 硬停。
L2 实时轨：tailer sidecar（inotify/manifest 重写触发；只读 manifest 验证过的
   记录；丢弃计数并显示；nice/cgroup 限）→ 注册表信封（身份键原样透传）→
   标准消息发布（事件型 RELIABLE+TRANSIENT_LOCAL，流式型 BEST_EFFORT+depth1）
   → foxglove_bridge（白名单 ^/debug/.*）→ Foxglove/RViz。零存储。
L3 传感器镜像（独立进程，永不入产品节点/tailer）：RGB→JPEG、深度→16bit PNG、
   云→3cm voxel；**计分运行硬关**；"诊断感知丢帧时镜像必关"守则（D555 史）。
L4 回灌轨：事后转码器（有界 sqlite 窗→MCAP，内嵌逐通道消息定义+解码冒烟）→
   回灌器 daemon 重发同契约话题（ROS_DOMAIN_ID 隔离、身份保序、限速）
   ∪ Foxglove 直接开 MCAP。
L5 前端：Foxglove 主布局（入库）；RViz2=现场快查；PlotJuggler=时序深挖；
   Rerun=离线 attempt-index 分析（条件项）。
自检层：共享渲染库 + CI 双渲染 diff fixture（matplotlib 管线 ≡ MarkerArray
   生成器）+ 渲染反例控制 + 黄金回归（历史战役重渲数值 diff）。
```

**带宽预算**：事件 KB 级（亚秒突发 ~8/s）无压力；传感器镜像 JPEG ~1-2MB/s +
voxel 云 ~1.3MB/s，总 viz ≈5-8MB/s；全速率数据只进录制。

## 5. 共享契约规格

- **事件注册表**（新非产品包 `luggage_viz_event_registry`）：append-only JSON
  schema + 内容哈希 manifest；命名沿用仓内既有惯例 `snake_case_vN`；只增不删不
  改义（每个被改义字段在历史上都变成永久 unknown）；弃用=标记永不删除；任何
  读取器遇未知 schema_id/版本 → 硬停报错（judge-passes-without-facts 不得在
  viz 层复发）。
- **种子家族**（1:1 镜像既有落盘记录，发布时不做再解释）：
  `placement.candidate`（←admission_candidate_v1）、`placement.admission_decision`
  （←bound_admission_replay_v1）、`search.attempt`、`search.progress`（折叠计数，
  见 §7 修正 1）、`atlas.query`、`plan.legs`、`execution.attach_dual_lane`、
  `capture.coverage`。
- **双戳时钟契约**：header.stamp=ROS 时域（live=now，回灌=原戳）；
  wall_monotonic_ns 原样进 payload；回灌时钟映射从文物内对推导（stage.json
  ros_stamp_ns vs manifest monotonic_ns）；不假设前端原生消费 clock_alignment。
- **渲染语义库**（`luggage_viz_render`，基于 scripts/figure_geom.py 扩展）：
  调色板、bbox 审计、像素探针、四点四高度、双框规则（名义 heading 旋转 / 包络
  轴对齐且按当次绑定朝向）、方向未落盘记录画不填充——两个画图 skill 的规则为
  需求规格。

## 6. 必显且 highlight 清单（历史复盘反推）

1. 不可区分窗口（客户端 vs 服务端双泳道间阴影带——absent≡delayed 同签名要可见）
2. 帧时间戳梳 + 关联策略带（±67ms）+ 缺失精确帧红/策略内邻居黄
3. 名义箱+包络双框（按绑定朝向）；未落盘朝向=不填充+标注，永不强行归因
4. 搜索钟摆计：可行带（atlas≥2 种子格）着色 × 已试点 × 配额剩余/消耗
5. 时钟域色条 + RTF（被动记录）曲线；bag 时长画成第二根"欺骗条"
6. 身份链（request_id/map_revision/geometry_hash 作为每条记录必填列，join 断裂标红）
7. 已知竞态先验（~1/20 URDF race 启动泳道标注带）
8. 每图伴随 JSON + 渲染反例自检

## 7. 实施阶段（红队修正已折入）

| 阶段 | 内容 | 量级 | 冻结影响 |
|---|---|---|---|
| **P0 契约先行** | 事件注册表 v1 + 渲染语义库 + CI 双渲染 diff fixture + 治理文档（判据只绑文件哈希；tap 例外条款=须附有界摘要 journal 记录且 tap 观察在战役判据中不可采信）；指明注册表哈希写入 campaign manifest 的**非冻结**写入者 | M | 零 |
| **P1 统一读取器** | 单绑定+解码 + 双源适配器 + fuzz（先做 torn manifest/截断记录两形状）+ 黄金回归（预算内：选 N 战役重渲数值 diff + **trace_json≡journal 等价 fixture**） | L | 零 |
| **P2 Live tailer** | inotify 触发、manifest 验证读、丢弃计数、资源受限、与回灌器 **ROS_DOMAIN_ID 隔离**；live 折叠**降范围为 admission store 可导出事实**（尝试速率/接受拒绝比/原因直方图）；furthest_stage 等计数器响应前不落盘——走下一冻结批加一种 journal 记录类型；**原子 manifest 写（tmp+rename）进产品冻结批**（tailer 依赖）；按 ~100Hz settle+O(N) 非原子重写做预算（修原子写后缓解） | M | 零（对冻结源） |
| **P2.5 停止线** | P2 须通过"历史战役端到端自测"（≥3 个含 g2/g3 失败战役，tailer→Foxglove 与黄金图数值 diff 全绿）才允许 P3/P4/P5 启动 | — | — |
| **P3 传感器镜像** | 独立进程+钉线程；**计分运行硬关**（无"或限流"备选）；观察者效应预算枚举全部新进程（bridge/前端/编码器）并 cgroup | M | 零 |
| **P4 回灌轨** | P0 spike：Humble rosbag2-MCAP 往返验证（败则退 mcap python 库，sqlite 仍无损主档）；转码器（内嵌逐通道消息定义+每通道解码冒烟+计数 diff；事件话题一并写入 MCAP 使直开模式完整）+ 回灌器 daemon + 历史语料 | L | 零 |
| **P5 源头原生 MCAP** | 装-pin storage-mcap；一次不计分验证窗；逐通道计数 diff+解码冒烟（robotarm_bags 写读版本偏差事故为前车之鉴） | M | **唯一触产品腿：一个批处理冻结窗** |
| **P6 条件项 Rerun** | 离线 archive/MCAP→.rrd 转换器（attempt-index 时间线、原生表格）；Rerun 严格派生消费者，零生产存在 | S | 零 |

**红队关键修正记录**（8 攻击全文见辩论输出）：①live 折叠计数器源码验证不可从盘
导出→降范围+冻结批记录类型；②有损墙移到发布层；③渲染语义=共享库+CI fixture 非
散文；④双戳时钟契约；⑤tailer 增量/容 torn 读/溢出重同步+原子写依赖；⑥域隔离；
⑦转码器内嵌 msgdef+解码冒烟（防"字节同不可解码"）；⑧镜像计分硬关+观察者预算全
枚举；另：黄金回归为显式预算工作、P2 停止线、tap 观察不可采信入判据。

## 8. 明确拒绝的替代方案

进程内 tap 默认化（第二出口=漂移温床）/ Rerun 主前端（第二 schema 世界）/
foxglove_msgs 新 IDL / rosbridge-JSON / sqlite 直读回灌主干 / 双独立实现（11/11
平行表达历史全漂移）/ 注册表只管名字不管语义 / 立即原生 MCAP（先 spike）/
镜像或截图入证据 / 朴素轮询 tail / 原始传感器直出 bridge / MCAP 或话题成为第二
判据源。

## 9. 验证（实施时执行）

1. P2.5 停止线：≥3 历史战役 tailer→Foxglove 与黄金图数值 diff
2. trace_json≡journal 等价 fixture 全绿（分叉=响亮产品 bug）
3. 观察者效应：门全关=产品字节/行为零差（DELTA-ZERO）；开启=全部 viz 进程在
   cgroup 内
4. fail-loud 演练：注入未知 schema 版本→各读取器硬停
5. 转码保真：逐通道计数 diff+内嵌定义解码冒烟全绿；原件哈希不变
6. 域隔离演练：live 战役与回灌并行互不串扰

## 10. 证据指针

- 中间结果/设施/成熟方案/带宽四路调研：workflow wf_00376992-c7b 输出
- 历史复盘（bug 矿脉/代际返工/工件需求/图族覆盖）：workflow wf_1cbc234b-ed7 输出
- 辩论（8 立场书+4 裁决+架构师+红队）：workflow wf_1a85f2d9-a65 输出
- 图族/几何规则积累：scripts/figure_geom.py、~/.claude/skills/{matplotlib-evidence-plot,
  elfin-container-figure}、scripts/production/packing_diagnosis/
- 根因战役：docs/status/evidence/{rigid_attachment_repair,final_qualification,
  refactor_bounded_closure,packing_search_coverage}/2026111[89]/
