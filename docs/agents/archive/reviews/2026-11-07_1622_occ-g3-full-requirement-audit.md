# 2026-11-07 -- 7d0f607b 全要求收口审计

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

结论：REQUEST_CHANGES，不能按“只差两组载荷字段”冻结G3C并进入计分。先修验证器和共同schema，再用离线重判确定最小补采范围。本轮不追加产品功能、性能或实机门；逐项依据G1 c7039905的I1–I4、V1–V3、A0–A5，以及已列F01–F10审计。

用户指定基线为7d0f607b9f616ecedff539aab0d641434f6caef3。当前工作树HEAD已到9333e988，故用git archive导出指定提交到/tmp/occ-audit-7d0f607b，只审指定快照；本结论不自动覆盖后续提交。所有工具脚本摘要落SOURCE.json。产品代码未改动，本轮未重新审G/C1/O全部实现；既有行为观测可保留，但“产品侧无block/双后端兼容已证”不能代替未完成的验收。

## Requirement coverage

| 冻结要求 | 审计路径与观察 | 状态 |
|---|---|---|
| I1 状态机/新epoch观测/幂等/reset | V2事件与recompute_case。对R01/R07/R08/R09仅极少通用证据即可被判官接受，无独立状态变更计数/恢复谓词复算 | 验证器未闭合；不否定已有产品单测 |
| I2 完整身份/时钟/robot | _chain_identity只backend/epoch；请求/实例/完整身份与robot屏障未完整join；deadline末端字段和30s关系未强制 | BLOCKED |
| I3 竞态旧token/分页/reset线性化 | R03有腿名和词汇，R03/R05/R12有部分时序；R04/R06等仍通用状态词，未逐请求核原token/页域/提交事实 | BLOCKED |
| I4 全消费者与独立几何oracle | 四消费者终态有记录，但oracle仅K01单载荷、未逐响应外部绑定；几何语义实测错误 | BLOCKED |
| V1十状态/真实正负例 | K02/K03/K06/K07无业务事实可通过；真实G K01候选全低置信声明 | BLOCKED |
| V2十二时序/健康恢复 | R01/R07–R11通用标签可通过；R12合法重启epoch变化反被拒绝；旧载荷缺epoch | BLOCKED |
| A0版本/输入/覆盖 | 内容存储、摘要、输入路径覆盖有改进；每角色/实例加载覆盖未证，输入路径一次覆盖不等于运行实例覆盖 | 部分实现，不能签全要求PASS |
| A1正式判官反作弊 | selftest的mutation循环直接judge_events；多条wiring直接_order_problems/oracle/helper，未通过正式归档入口与顶层退出 | 不符合V3明确接线要求 |
| A2/A3/A4业务门 | 根据已实现检查统计通过，缺少上述必需断言；旧身份NE还被移走 | 当前PASS不足以认证 |
| A5回归/完整账本/重放 | suite/junit等有改进；ledger必需NE未传播；schema、event_seq/capture drop/完整join未实现统一校验 | 未闭合 |

本表是全冻结要求到当前验证器的覆盖审计，不是宣称产品每条实现均有缺陷。未进行新的ROS/实机/性能测试；没有重跑184。

## Findings

### B1 — 几何oracle存在可测错误，而非仅缺外部绑定

`oracle.py::verify_candidate/_cells_under`，冻结I4与V1 K01/K02/K03：

- chamfer公式与基线descriptor反向。cbdd5364的container_geometry.y_max_at_z规定floor_z处floor_y，wall_z处wall_y，斜率为正并以floor_z为原点；oracle用floor_y+(wall_y-floor_y)*(1-z/wall_z)，方向相反且忽略floor_z。控制中低处伸进斜面的箱子PASS，上方合法宽区域反而FAIL。
- 仅检查cell中心是否落在footprint，漏掉有正面积交叠但中心在外的occupied边缘格。2cm格中构造5mm边缘交叠仍PASS，违背完整体积/半开区间覆盖要求。
- 5cm contact_tol被用于吞掉正体积occupied重叠：1cm穿透实测PASS。支持接触容差不能替代碰撞判据。
- 未检查下地板/非有限z，低于地板候选及z=-inf实测PASS（低confidence路径）。候选数值、尺寸、yaw合法集应先统一校验。
- 使用AABB替代旋转矩形而未检查yaw只在0/90允许集；same_layer_clearance_m只声明未使用。合法yaw/清隙/策略必须来自冻结C参数，不能默认值变成事实。

这些控制均针对oracle自身，不证明实际产品候选碰撞。几何算法须按要求修正后离线重算所有受影响候选载荷；不能仅对新增反例做专用拒绝。

### B2 — K01观测known-free正例未证明，候选集合范围未闭合

直接读run04四份K01_oracle.json：G-cuboid与G-chamfer各24候选，confidence>=0.5数量均0；O两组各24/24。冻结§4明确S-free需有可放的观测known-free区域，K01正例应证明该路径。G目前证明的低confidence/hypothetical候选不能充作该正例。原因可能是夹具覆盖、适配或产品行为，当前不归因，只记该正例未闭合。

判官只取最后oracle_payload_ref，payload.map_identity与自身surface比较；未对外部真实请求/已接纳图/候选ID全集绑定。E2/E4等另一次请求的候选、其他case返回的合法候选也未见对应全载荷独立oracle接线。按I4全返回候选范围盘点，不能预先承诺只重跑K01就足够。明确hypothetical与可执行授权边界，不能用低confidence绕过unknown/support检查完成K01。

### B3 — V1/V2大量业务断言仍是通用“有行/有词”

`judge_events/recompute_case`：实测K02/K03/K06/K07/R01一个PASS终态加任意OK datum_probe均返回[]；R07/R08/R09/R10/R11加identity matched的probe也返回[]。没有真实冲突候选、geometry拒绝、旧写提交、第二reset、幂等冲突、乱序状态或robot屏障事实。

必须给全部22种case逐项列出事件事实与判定函数，而不仅加严R03/R05/R12。typed词汇串也不能代替结构化状态、操作ID和因果关联。缺原始事实明确NE，先离线盘点是否已有足够行，不直接扩大重采。

### B4 — 顺序身份join仍不完整且误拒合法重启

同backend同epoch不同request_id的R03四段实测顺序检查返回[]。_chain_identity未包含请求/操作/生产者实例；reset只需ID非空与state=OK，不核对请求回执的一致关联。epoch变换仅允许邻接reset，R12合法O重启2→1实测被判“epoch changed outside a reset segment”。这不是字段补齐后自然解决，需要先明确reset与restart两类转换。

reset_case和stage仍用substring匹配；多个同identity候选行取最小时间，不能保证是同一事务。冻结关系应以真实parent/request/operation回执连接，并有歧义拒绝规则。

### B5 — deadline三时刻未按声明完整核验

`recompute_case`要求start/deadline但不要求terminal；实测K04有效拒绝载荷缺terminal仍无问题，deadline=100/start=1（远非30秒）也无问题。没有强制start≤terminal≤deadline、deadline=start+30e9、同钟域、重试沿原预算。末端缺失必须NE，时间倒置/超限/重试重置必须拒绝。

### B6 — A1还不是冻结要求的正式磁盘入口

V3明文禁止仅直调check函数。selftest里的12族主要调judge_events，w16/w20直接_order_problems，w18直接oracle；因此selftest命令虽然是CLI，其内部负例没有经过judge_archive/合并与退出码链。与本轮NE被滤掉正好同类：helper报问题，不保证门阻断。每族应构造坏归档跑正式入口，并配同入口健康对照；规则命中须相对健康控制新出现而非旧缺陷噪声。

### B7 — A5必需NE被隐藏、账本完整性检查不全

run04/VERDICT_v2实物ledger.state=PASS且not_evaluated_detail含六项epoch-join NE。源判官先从group_problems删掉order_ne，再在ledger状态仅检查hard/deadline，不检查order_ne。修复须让必需NE传播至对应业务门与A5，顶层NOT-ALL-PASS。

ledger.load_events仍普通json.loads；judge主要查(case,subprobe)终态重复与integrate ID重复，未完整校验公共schema、event_seq、实例、完整请求关联和capture drop。原§5/§7的完整率要求尚未被形式化实现。不能在PASS detail另放NE文本就称诚实验收。

### B8 — A0从“每路径一次”到“每运行实例”的覆盖仍需证据

a0_verify已比较冻结input路径集合与probed_inputs，旧“删全部22条”反例已被修复；但集合按path去重，不能识别某次重启实例的输入探针缺失。chains在spawn前扫描命令字符串记录name/path/hash，没有PID/starttime/launch实例和实际加载关联。冻结每角色/实例的探针义务，核验记录来自该实例；外置输入和源码字节未变的控制路径应保留，缺真实加载证明的部分NE。

### B9 — 历史兼容结论与最小补采范围须以审计结果重定

“G/C1/O零改动”说明产品提交稳定，不能推出所有验收要求已答。6时序+4K01是已知字段缺口的下限；B3/B1/B2可能要求其他单元的载荷或修正夹具。先完成逐要求字段盘点，能盘上证明的复用、缺什么补什么。不预先承诺20分钟、不重跑全矩阵作为默认。

## Acceptance

共同契约草案已落`docs/plans/OCC_COMPAT_EVENT_CONTRACT_G3C_20261107.md`，是已有要求的字段化与断言化，尚非冻结通过。

执行顺序：

1. 按B1–B8修齐工具，完善要求→事件字段→校验函数→坏归档控制四列表。共同schema用于驱动与判官，但判官不能依赖驱动自报PASS。
2. 先离线验证：几何健康/非法边界；全部K/R正反语义；同epoch跨请求/合法重启；deadline缺失/倒置/超限/重试；必需NE门级传播；每实例输入覆盖。控制经正式归档入口与顶层退出码，所有必需控制命中。
3. 对run04/run05和旧正例载荷离线重判到新目录，输出逐ID PASS/FAIL/NE与缺载荷字段。依据结果生成最小补采矩阵，不能先指定旧NE全可回填。
4. 对新增字段做短链非计分预演：字段必须来自实际产品边界、oracle与身份链可独立重算。达到数据完整与判官区分度后冻结G3C精确提交、schema和输入。
5. 一次执行获准的最小矩阵并正式重判/合并；替代源A0/A1/A5全PASS且目标业务断言全PASS，原失败留档。必需NE清零才可称当前候选兼容验收完成。

不以N连过宣称可靠性，本轮仍是确定性功能覆盖。产品优化、共同集成、默认后端选择另任务。

## Verification

证据根`docs/status/evidence/occ_grid_consumer_compat_20261105/audit_7d0f607b/`：

- SOURCE.json：精确目标提交、导出位置、工具文件摘要。
- controls.py / RESULTS.json：真实函数路径的健康控制与几何、业务证据、deadline、join反例。返回[]代表未发现问题，不是合法性证明。脚本未通过完整CLI，不能替代修复方正式入口负例验收。
- K01_COVERAGE.json：真实四组候选数量/置信声明计数及原载荷摘要。

未对全部源码/硬件执行穷尽认证。此次是对所有冻结要求的验证器覆盖审计；已发现阻断点足以否定“只差两组字段”。HEAD已前进，后续修复应逐项给出变更和正式入口证据，不要求重复审计无变更的已确认部分。

## Pointers

- docs/plans/OCC_GRID_CONSUMER_COMPAT_G1_20261105.md
- docs/plans/OCC_COMPAT_EVENT_CONTRACT_G3C_20261107.md
- docs/agents/reviews/2026-11-06_2350_occ-g2-complete-judge-audit.md
- docs/agents/reviews/2026-11-07_1604_occ-g3-ne-propagation.md
- docs/status/evidence/occ_grid_consumer_compat_20261105/audit_7d0f607b/
- cbdd5364:src/luggage_description/luggage_description/container_geometry.py:y_max_at_z
