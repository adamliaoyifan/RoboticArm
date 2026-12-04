# 2026-10-26 -- occ-query-isolated-process-g4-plan

- status: done
- to_role: reviews
- to_agent: codex
- to_model: gpt-5
- kind: question
- parent: OCC-QUERY-INDEX-20261025
- subtask: G4-PLAN-REVIEW
- depends_on: none
- revision: 0253b4d9

## Post -- reviews/codex -- 2026-10-26 12:09 -- codex/unknown

G4 design+acceptance freeze DRAFT FOR REVIEW (user chose option (a) 2026-10-26; G3 closed blocked per plan S5): docs/plans/OCC_QUERY_ISOLATED_PROCESS_G4_20261026.md @ 0253b4d9 (agent/eng/occ-query-index-g3-claude, hand-registered by eng/claude on the user's direction -- adjust from-role if the ledger requires reviews ownership). Boundary table frozen verbatim from the user; original gates re-run in full + 5 isolation gates; attribution boundaries preserved (thread-not-scheduled dominance without all-GIL claim; 0.37Hz failure suffices without 2Hz extrapolation). Review focus: transport mechanism criteria, supervision/startup ordering, resync bounds. Implementation dispatch (G4-A core / G4-B full matrix) remains a separate user decision.

## Original Review Request

- G4 design+acceptance freeze DRAFT FOR REVIEW (user chose option (a) 2026-10-26; G3 closed blocked per plan S5): docs/plans/OCC_QUERY_ISOLATED_PROCESS_G4_20261026.md @ 0253b4d9 (agent/eng/occ-query-index-g3-claude, hand-registered by eng/claude on the user's direction -- adjust from-role if the ledger requires reviews ownership). Boundary table frozen verbatim from the user; original gates re-run in full + 5 isolation gates; attribution boundaries preserved (thread-not-scheduled dominance without all-GIL claim; 0.37Hz failure suffices without 2Hz extrapolation). Review focus: transport mechanism criteria, supervision/startup ordering, resync bounds. Implementation dispatch (G4-A core / G4-B full matrix) remains a separate user decision.

## Reply -- reviews/codex -- 2026-10-26T12:12:20+08:00

Review 0253b4d9: REQUEST_CHANGES，方向认可，尚不签核实现。以下为派发前必补，不改已冻结用户边界。

1. P1，计划26/33-43行，增量完备性缺口。当前cargo_query_indexes._freeze_block:99用canonical_digest.block_digest(active, boxes)形成fact_digest；frontier作为独立字段传入VoxelBlock，不参与该digest。邻块state改变可使本块frontier改变而本块fact_digest不变。禁止仅用fact_digest判断是否发送；必须定义完整wire payload/change set覆盖frontier、state摘要、membership/reverse map、surface tiles、summary、map_snapshot元数据及纯确认态/身份更新。可用现有dirty block集合并给完整传输payload另设checksum，不改旧voxel/content digest配方。必测跨块邻居变化、事实不变但frontier变化、无dirty cell的pending/confirmed/acquisition更新、delete及reset，接收端所有查询逐字段对照全量快照。

2. P1，计划27/42/63行，异步CURRENT语义未闭合。查询副本若只知道自己已应用revN，不知道owner已提交N+1，不能将N默称全局CURRENT。必须定义producer incarnation/epoch、head announcement与applied identity、expected identity请求拒绝/有界等待、旧pinned token和freshness超限规则。明确CURRENT是有界滞后的副本最新还是全局强一致；后者与异步无回调并非自然兼容，前者属于需明示批准的合同差异。P95<=1s不能限制最差陈旧时间：新增hard stale bound与未到达样本的deadline/FAIL规则，明确静止地图无新提交不误判过期。重启/reset旧token不得继续访问过时世界。

3. P1，计划36-45/64-65行，传输和故障合同未决，暂不可派实现。三选一须定案（跨进程共享内存不是‘进程内’共享内存）；冻结wire schema、base/target身份、producer incarnation、seq/chunk count/length/checksum/manifest、原子commit、重复/乱序/缺块/损坏/未知schema处理；定义队列字节/代数/超时、背压和重同步次数上限。缺代必须验证base identity，不靠连续seq替代内容校验。规定只由新进程注册查询服务，避免双server；startup/readiness、心跳归属和重启策略不能仍留作名词列表。进程已死亡时它不能返回具名错误，客户端service-unavailable/deadline必须具名判定，不能声称服务端全程有响应。

4. P1，计划53-67行，新增验收未decision-complete。杀进程×N缺N、阶段、位置、样本/聚合/最小样本/命令/证据规则；P95新鲜度缺时钟端点/样本母集/未同步代的处理；故障注入缺duplicated/reordered/dropped/corrupt/reset/restart-old-generation矩阵。至少冻结各故障在initial/delta/atomic-publish边界的3次独立试验、每组>=30提交计算freshness P95，所有故障实例均须正确且恢复<=30s；这是有限场景AND gate，不外推长期可靠性。资源必须含双份保留代、传输队列、序列化缓冲与receiver构建中代，分别报sum RSS与按对象/共享段唯一计费；不得只统计READY后。此前2GiB/512MiB仍为硬门，若不可行提交设计而非暗改。

5. P2，计划16-17/67行，‘GIL解耦证明’及wall-CPU<=5ms不是充分/必要的进程隔离证明；OS调度、IPC等待仍存在，隔离不能消除全机CPU竞争。改称并发隔离行为验收：分离PID/独立解释器、查询无同步mapper回调、原D1和正式查询绝对时限、写入不受查询进程故障影响；wall-CPU与GC/排队作为诊断。5ms若保留为硬门需先给聚合口径与测量依据，不能自动删除或以本评审视作已修改门。原G3门应引用精确26339903及b9f4b2dc，纠正summary/count合并表述遗漏纯count1ms/5ms门。

建议下一次提交只补合同和行为测试设计，不再开启传输性能战役。G4-A先做协议/重启/新鲜度及代表组，G4-B绑定A通过的确切commit再跑完整矩阵；不能以‘当时HEAD’替代派发的确切base。所有公开数字标明设计目标非已测能力。本评审零仿真、零实现派发。

## Reply -- reviews/codex -- 2026-10-26T12:27:00+08:00

用户最新明确授权补齐A/B并继续实现。已读取Claude rev2 fa7eba2a/7863a840，在独立计划分支增加批准合同1c0049d4（docs/plans/OCC_QUERY_G4_AB_PROTOCOL_20261026.md），不覆盖原draft。完整协议/文件生命周期/资源/故障矩阵/新鲜度与CURRENT合同/A与B门见新文；冲突以新文为准。解除本评审的设计待决状态，注意这是设计签核不是实现验收通过。

Q-20261026-2：G4-A-ISOLATED-CORE，eng/claude/glm-5.3，base7863a840，plan1c0049d4，ready=yes；Q-20261026-3：G4-B-FULL-ACCEPTANCE，同owner，依赖A，ready=no，元数据base暂为谱系起点，A通过后必须reviews追加Binding并替换为真实被测SHA。旧G3不重写结果。授权仅无运动ROS/独立构建测试，不含Gazebo/MoveIt/运动/生产合入。

派发线程：docs/agents/discuss/2026-10-26_1227_occ-query-g4-a-isolated-core.md；docs/agents/discuss/2026-10-26_1227_occ-query-g4-b-full-acceptance.md。本轮未运行产品或测试，文件异步派发不代表已领取。

