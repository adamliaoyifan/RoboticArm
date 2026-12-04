# Placement P0–P2 共用采集合同

- status: planned_not_executed
- base_revision: 3460810f7d733bd5579f2579a350bd10c87cf932
- scope: 采集与决策，不在本计划中改变几何、评分顺序或上线新停止策略

## 1. 文档与目标

- [改进预算采集计划](PLACEMENT_IMPROVEMENT_COLLECTION_20261203.md)
- [紧凑性采集计划](PLACEMENT_COMPACTNESS_COLLECTION_20261203.md)

O 是要回答的决策问题；小O是可独立交付的问题；KR是必须采集并可复算的指标。
采集通过不等于性能提升。每个必需KR对声明的每个单元均满足才是该采集门通过；
这是数据完整性的AND，不是机器人成功率门，不以5/5推断可靠性。
不凭“采集完成”标记代替字段审计。无样本/缺输入用not_evaluated，不填0或默认值。

## 2. 冻结输入、环境和样本

所有路径以主工作区为根，源码/安装以指定worktree为根。

|输入集合|明确范围|用途|
|---|---|---|
|H0|placement_priority_closed_loop/20261203/scored下旧包络首次失败；3e4bf54a，125绑定/71位置|停止原因/几何反例；不作同几何性能对照|
|H1–H5|planar_payload_closed_loop/20261203/scored/n5/driver中5份prepare_trace*.json，按实际箱序关联manifest|耗时、采纳曲线、候选漏斗|
|D1–D5|由H1–H5对应请求导出的完整准备夹具|只读同输入准备回放；不可将五个不同历史状态拼成新的连续闭环|
|E|由H1–H5按耗时计划规则选取的至多40条独立连接请求|EIT*/RRTConnect与直连对照|
|G2–G4|D2–D4冻结场景和紧凑性计划定义的挑战位置|几何、生成覆盖及运动机会归因|

前两集合完整前缀为 `docs/status/evidence/`。复算入口：
`docs/status/evidence/priority_review/20261203/recount.py`，输出incumbents.json及输入哈希。
历史最新分析：worktree下docs/status/PRIORITY_NEXT_OPTIMIZATION_20261203.md。

每个D必须包含原始Prepare请求、测量/抓取域、起始关节、机器人/工具/URDF与资源
身份、容器几何/TF、完整PlanningScene与ACM、O体积/表面/货物权威记录、参数、
种子、截止规则、地图有效性。request CDR本身通常不含全部外部端口返回，不足以
声明可回放。缺件列入input_inventory.json，replay_possible=false，不补默认场景。

冻结profile沿用H：canonical+priority，planar_padding_m=0.01，RGB-D observed-only，
1200s请求，32/64/32额度，5s连接，ordered，1GiB会话账，现有认证预留，
ompl_totg。完整展开实际连接状态检查上限、碰撞步长、速度/加速度、CPU资源、
局部IK与认证额度等到resolved_config.json；不得只写“默认”。未解析项阻断计时比较。

新instrumented构建需独立commit、干净源码、安装来源检查和build manifest；与
3460810f源码差异只含诊断与回放接线，算法差异单列。开始后不可修改受测构建。
允许证据目录新增，源码/配置变化则中止本代并保存原结果。历史代码/证据不覆盖。

离线顺序执行，一个native worker，固定两个完整物理核（全部SMT sibling固定为同一组），
OMP/OPENBLAS/MKL线程均1。用lscpu -e=CPU,CORE,SOCKET,ONLINE生成cpu_topology.json，
选两个无其他任务占用的核；不能仅按逻辑CPU编号假定两个物理核。实际列表写入命令。
每单元新进程、相同缓存初态；仅请求内允许原有路径缓存。不得继承上单元经验。
完整准备种子0、1，每单元一次；连接矩阵种子0、1，每单元一次。无成功重试挑选。
实验组墙钟硬上限（包含启动/落盘）：完整准备10单元4h；固定候选6单元3h；
连接矩阵2h。达到组上限不发起新单元，保留在途单元终态并将剩余项记未执行；
不得缩短单元额度补齐矩阵。开发/诊断接线不冒充这三个实验组的计时。

## 3. 唯一身份和时钟

T0：campaign/run/case、box/observation、源码/安装/接口版本、profile/input SHA256、
每个场景与货物版本、机器/CPU/并行度、命令、资源初态、开始/结束、缺失和清理状态。
T1共同字段：event_seq、event_type、host/process、monotonic_ns、sim_ns（可空）、
request_id、position_id、binding_id、branch_id、work_id、attempt_id、rpc_id、parent_span_id、
scene/ACM/payload/constraint digest、status、reason、input_ref、output_ref。
位置身份是精确位姿+姿态+支撑；binding、joint branch、RPC不可混算。原始joint winding保留。

墙钟用同机monotonic；UTC只作定位，仿真钟单列。跨机不能直接相减，需校时误差界。
span包含owner、parent、start/end、thread；父子耗时不能相加。RPC区分排队、序列化、
发送、服务端接收/处理/响应、客户端返回/校验。缺少时戳则标unknown_segment，不能
把整段自动归给求解器。并发以区间并集/关键路径报告，CPU时间另账。

## 4. 常开记录、唯一原始输入与有界传感器窗

T0/T1保留可读JSON/CSV；大事件流JSONL可无损Zstd，保留可读索引。场景、地图、
CDR和路径按SHA256只存一次；每个实际调用保留真实rpc_id，命中只记录引用。
不因重复输入合并尝试结果，不删除失败。旧证据只引用不复制、不改压缩任务。

|边界|T1常开|触发|T2/T3内容|窗口|限额及检查|
|---|---|---|---|---|---|
|输入/冻结场景|所有身份、大小、版本、时间|缺件/身份错|完整输入和原始返回各一份|精确请求，不需视频|两计划共用输入blobs；逐hash恢复检查|
|生成/筛选/评分|每个提案/绑定的来源、分数、状态|漏点、异常拒绝|候选+支撑+几何+实际检查参数；ROI引用完整地图|该生成访问/冻结版本|每请求T1未压缩≤64MiB，达到上限停止扩展并声明证据不足|
|IK/连接/认证|每次attempt/grant/span/status|失败、超时、证书未采纳|完整请求/响应、路径、种子、阶段场景一次|精确调用，无连续内存全dump|离线每准备单元≤2GiB，原生矩阵每direct配置≤16GiB|
|incumbent/退出|每次证书、比较、最终pending及原因|错序/假改善/错误停止|前后分数字段、证书身份、候选工作依赖|精确事件前后状态|与T1同预算|
|新live释放/后续读图|版本、top gate、authority/scene/map一致性|每箱释放成功或首次异常|释放前和top接受后的地图、货物、测量；传感器环形窗|围绕释放/首异常前10s后5s（仿真钟），另记墙钟|沿用2GiB ring，≤7个窗口；单次run≤32GiB|
|疑似错误阻挡来源|阻挡格及引用|P1离线无法归因|仅该格/ROI的射线、mask、TF和融合记录|释放窗；无历史首次写入则明确未知|T3单个ROI≤1GiB；T3耗时不进性能比较|

新live复用已冻结collector，不修改db3/MCAP格式。若换MCAP+Zstd，必须另代完成
writer/snapshot/auditor/replay验证后才使用；本计划不以换格式作为前置。
closed完整bag如需归档按elfin-evidence-storage无损Zstd并核验，不处理其他agent的归档。

传感器主题固定沿用H manifest中的17项：
`/camera/color/image_raw`, `/camera/depth/image_raw`, `/camera/depth/camera_info`,
`/luggage/preprocessed/camera/color/image`, `/luggage/preprocessed/camera/depth/image`,
`/luggage/preprocessed/camera/depth/camera_info`, `/tf`, `/tf_static`, `/joint_states`,
`/uld_occ_observer/receipts`, `/uld_occ_observer/validity`, `/luggage/suction_top_domain_v2`,
`/cargo_map/physical_input_status`, `/luggage/cargo_map/validity`,
`/luggage/observation/status`, `/luggage/observation/self_mask_status`, `/clock`。
实际offered/requested QoS、类型hash和发布频率必须在预演展开到capture_contract.json。
没有QoS展开不启动计分。/tf_static及camera_info允许窗口前最后有效样本，保存来源；
其他必需连续主题窗口覆盖10+5s且最大空隙≤1s；发布者本来不连续的receipt/status
按该窗口全部事件、序列连续性和状态有效区间核验，不捏造1Hz要求。

两计划新增证据共享总上限128GiB（不含引用历史）；离线累计≤64GiB；live每轮32GiB。
live启动保留原148GiB可用空间门；离线需本单元最大配额+20GiB空闲，恢复另加未压缩量。
遇资源不足不删除历史，不换更低分辨率，不把缺证据写成“不存在问题”。

## 5. 采集健康KR（两计划共同必需）

- manifest与输入引用可解析率100%；文件hash校验100%；重复heavy input只存一份。
- 全部已发起work有终态或明确inflight/cancelled-at-close；关联孤儿数0；丢T1事件0。
- 数据缺失/超限/截断必须显式标记，相关KR不得通过；记录缺失率及原因分布。
- 记录trace emit墙钟、collector CPU秒、写入字节和峰值RSS（1Hz）。emit墙钟/请求
  墙钟≤5%，collector CPU秒/请求墙钟≤0.05；超出则标diagnostic-only，不报告性能收益。
  这两个量不等于完整反事实性能开销；需要因果开销时另做相同回放的开关对照。
- 传感器窗口按上一节全部通过；历史成功未触发failure窗口不等于“记录了所需射线”。
- 至少一次每种新blob类型无损恢复并经实际解码器读取；sensor bag由ros2 bag info和
  对应消费者核验，不以压缩程序退出0代替。恢复不调用执行服务。

## 6. 执行流程与现有入口

P0先input_inventory→现有trace复算→字段缺口表；P1补诊断与行为控制→独立安装→
冻结inputs/commands/resolved_config→非计分接线；P2才跑计划矩阵。采集缺陷修复新代，
原始失败不覆盖。新增导出器/报表程序目前尚未实现，不能把以下输出名当作已有工具。

现有命令入口（从该worktree执行；所有变量必须来自冻结manifest，不手输默认场景）：

```bash
scripts/production/run.sh /usr/bin/python3 scripts/production/check_install.py --output "$E/install.json"
scripts/production/run.sh /usr/bin/python3 scripts/production/preparation_backend_replay.py \
  --inputs "$D" --case "$CASE" --seed "$SEED" --backend eit_star \
  --search-mode canonical --placement-policy priority --interface v2 --routing ordered \
  --direct-check off --session-max-bytes 1073741824 --domain "$DOMAIN" \
  --cpus "${CPUS[@]}" --evidence "$E/preparation"
scripts/production/run.sh /usr/bin/python3 scripts/production/connection_backend_replay.py \
  --inputs "$EDGE_INPUTS" --evidence "$E/edges" --backends eit_star rrt_connect \
  --seeds 0 1 --direct-check "$DIRECT" --session-mode v2 --domain "$DOMAIN" --disk-limit-gib 16
```

完整准备还必须按D供应canonical cargo inputs、pipeline mode与repair配置；导出器需
核对现有CLI可无损传递profile各参数，不能传递则先修回放接线再评分。上面是入口模板，
展开后的完整argv必须记录；不是可跳过这项核对的最终命令。
连接选样写成独立完整inputs集合；禁止运行时--limit截断冒充矩阵完成。

live默认不需要；仅历史缺关键采集输入且离线无法恢复时，两个计划共享一次
相同5箱fresh-world诊断运行，保持3460810f算法及相同箱序/初始位姿，最多5箱。
启动仍用production rehearsal/run和原scored manifest中的driver命令（新evidence路径），
单Gazebo、预演≤180s+清理90s；driver上限12000s、每箱准备/执行1200s。顶面通过后
不加侧视或候选触发补观测。预演失败不开始计分；计分失败保存首现场，不补跑选好结果。
已有仿真则排队，不停止他人的栈；结束按scripts/stop_sim.sh安全终止并记录残留。
GT/物理参考单独目录，只做离线评估，不进入planner。实际合格settled参考缺失时，
只能报告感知/模型间距，不能声称真实间距。

每个run需展开真实topic/QoS、CPU、argv和构建身份后才能dispatch_ready。
本次交付是采集计划，不是已派发实验；未解析项在instrumentation阶段落实。
