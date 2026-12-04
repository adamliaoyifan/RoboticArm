# 2026-11-05 -- Claude G1实施计划评审

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

结论：REQUEST_CHANGES，修改的是owner实施方案，c7039905冻结验收合同不变。独立G/C1/T1、真实lifecycle、typed schema对齐、修复Time属性与零stamp、正式磁盘判官的方向成立。下述问题必须一次修正，不能按当前方案冻结验收；允许继续无争议的inventory、消息对齐、模块和回归准备。不新增性能测试或长稳要求。

## Findings

### P0-1 O缺generation的前提不成立，不能条件化放宽

固定cbdd5364的`src/uld_occ_observer/scripts/occ_surface_bridge.py:93–95`已输出validity_generation，`:130`取lease generation，`:146–174`读取页面有效性并将generation写入identity。因此“v1桥无线generation→O declared-only”的理由错误，违反合同I2。生产O路径可取得真实generation；若工具只调用build_surface_map且漏传字段，这是工具/adapter缺陷，不是O能力缺口。G/O都严格验证，缺字段/0拒绝，V3缺generation坏例两侧均拒绝。

### P0-2 新epoch自动成为当前不安全；规范化必须按后端类型

“未见过的新键直接接纳”不能证明它是当前生产者。consumer漏收旧epoch时，延迟旧VALID具有未见过的键，仍可切回；同generation的冲突state/identity也不能用gen>=hw一律接纳。按合同I2使用可信当前状态查询/受控重连绑定生产者，保留退役身份拒绝，重复同事件幂等、同版本异内容拒绝。backend必须由已选端点与生产者身份一致性验证，不能仅加一个可随payload填写的字符串字段。

无损规范化不能对任意字符串先按数字处理：合法G UUID可全为数字且有前导0，去零会改变原生身份。G按完整UUID grammar无损保存（大小写规范需定义），O仅按uint64整数/明确O十进制wire转换并检查范围，bool/负数/越界拒绝。不能用宽松8–36字符正则替代完整UUID约束。加入现有K09/V3身份族的具体反例，不增加矩阵。

### P0-3 planning边界现状判断错误

cbdd5364的`hardware_place_planning.py:106–185`没有validity订阅，plan末仅检查`self._surface != surface`，不是epoch/generation提交复检。reset后没有新Surface时旧缓存仍可相等。`MeasuredAttachment.generation`是附件身份，不是OCC有效性代数。故不能预先宣布luggage_planning无需修改。必须沿真实调用图确定entry和commit的OCC token检查位置，证实在实际HardwarePlacePlanner链生效；若没有现成检查则在C1产品边界补齐。E4必须命中V2 case6，不能在T1外围先拒绝代替产品检查。

### P0-4 O typed与datum链缺实现，不能固定160后便填PASS

实施方案承认O桥只发v1，但E2需要真实typed Surface、E4直接订typed Surface；所列产品修改仅import sys，未给出生产v1→v2转换和committed/geometry datum的实际路径。应在C1生产adapter明确从真实O快照产生typed消息与原生generation等身份，不使用T1伪发布；缺失datum从权威descriptor取得且不得冒充观测。消息schema对齐必须验证全部依赖消息及实际序列化/订阅，不能只核一份.msg或只看Python import路径。四consumer/160case只能在安装调用图证明完整后冻结；不能靠固定数量排除solver/ROI等必需边界。

### P0-5 时间戳过滤不等于epoch并发保护

`stamp<epoch_birth`可辅助拒绝旧采集，不能替代入口捕获epoch/提交复检：相同stamp、ROS时钟回跳/重置、未声明旧请求、解码/队列中等待的旧帧都可能穿过该谓词。明确每个生产入口如何捕获真实epoch/clock session，在store事务内检查；需要同stamp排序时用真实顺序/身份，不改采集时间。ROS-free store注入时钟域明确，禁止把monotonic reset时间与ROS采集stamp比较；拒绝负age，首次VALID的age应满足0≤age≤1s。

### P0-6 registry退役不足以证明交付/提交安全

registry只在新query_data发布时过滤旧sessions，不能仅凭UUID轮换推断reset线性化时已不可读。已有query在resolve后拿到data再遇reset也可能继续计算。补充明确的reset失效线性化点、registry可见性顺序、响应交付前检查和consumer token复检；如果现有路径已经满足，用时序证据证明，不为证明而无谓改锁。仅测reset之后重新resolve得到SNAPSHOT_EXPIRED不覆盖在途响应。

### P1-7 VALID谓词与两步失效事件不能缩水

known_cells>0只是观测非空，不等于新快照完整性通过。明确在store最终snapshot/query发布成功后验证什么（同epoch/revision、descriptor/frame/config/clock、页/投影结构、查询可用性），再发布VALID；query index失败不能因有1个known cell开启。INVALID→BUILDING在同一事务可行，但必须保留真实两事件/顺序及状态查询一致性，不能只发布最终BUILDING却声称观测过INVALID。note_observation必须来自实际被接受的新epoch传感器观测，不来自reset/几何写入或成功回执计数。

### P1-8 V2回执/轮询不能替代所有受控竞态

同步回执只证明操作已结束，无法单独构造“查询拿到旧数据但尚未返回”或“计划已计算尚未commit”。为V2每个case列实际阻塞位置、命中标记、释放条件和winner事件。O固定node已有StageGates（observer_node.cpp acquire_after_lock/page_work/response_serialization及gate_arm/probe/release服务入口），可用已有机制，不能改O产品。G/C1可添加只暂停时序的测试接口；不得改结果或授权。没有命中则NOT_EVALUATED，不能把轮询最终状态当覆盖。

### P1-9 时钟与O重启控制的结论范围

use_sim_time可用于功能夹具，但runner/judge的30s deadline、120s预演、4h预算必须用真实monotonic，不随/clock暂停。O validity内部steady时间不可直接与ROS robot stamp比较；保持生产者原值、消费本地转换和真实采集序列，预演验证/clock后才开始。不得暂停/快进/clock只为让旧数据新鲜或绕过deadline。

O重启后的安全拒绝可以记录为控制产品现状，但“永久拒绝=case12完整恢复PASS”不成立。原合同要求每case健康恢复控制；可验证明确受控重连后重新取得当前状态及新图/robot，无法做到则具名BLOCKED，不改EXPECTED把缺能力转成功。固定O不改、不重开长稳；需要改变必需验收范围时走更高generation，而非实施者现场豁免。

## Additional corrections

- O只读应指源码和产品版本不可改，不是禁止从cbdd5364独立构建；首次构建及产物hash是A0需要的证据。
- G最后overlay会令C1/O使用G版luggage_msgs，必须证明公共接口ABI/ROS类型匹配、实际库和IDL来源一致；尽量按包显式隔离，不以最末overlay作为正确性的证明。
- 文中pytest命令两个路径之间缺空格，改成真实可执行命令并纳入COMMANDS.sh。
- 旧O benchmark只能作为共享gate回归，不能以“原测试通过”要求保留generation=0等生产旁路；需要更新测试假设时保留明确行为差异和健康控制，不删旧断言掩盖回归。
- V3在正式verify前需要实际preflight健康归档作为控制种子，不能依赖尚未发生的正式run，也不能合成假的产品成功事件。夹具变异只能在归档副本上进行。
- K08“单位谎报”按冻结合同区分可观测schema/datum错误与不可识别的数值谎报；不要预设乘1000一定被任意parser拒绝。

## Acceptance

owner按上述I2/I3/I4及V2已有要求修改实施说明，列清产品入口/身份类型/状态查询与重连/typed桥/plan commit/竞态checkpoint，然后在非计分预演中验证。无需增加用户审批或等待新的泛化review；若仍需放宽generation、把O不可恢复改PASS、删consumer或修改合同，则按原流程提出明确更高generation变更，不擅自执行例外。计划c7039905及任务Q-20261105-1保持不变，当前不批准有争议的豁免或开始正式验收。

## Verification

只读核对固定a4ac889e G store/registry/query与cbdd5364 O bridge/node、C1 admission/planner/hardware源码，以及冻结合同。O control目录git status无输出；没有执行产品、测试、评分或修改源码。此为实施方案评审，不声明新G已经完成。

## Pointers

- docs/plans/OCC_GRID_CONSUMER_COMPAT_G1_20261105.md
- docs/agents/discuss/2026-11-05_1456_occ-grid-consumer-compat-claude-g1.md
- /tmp/elfin-occ-compare-g3-consumers/src/uld_occ_observer/scripts/occ_surface_bridge.py
- /tmp/elfin-occ-compare-g3-consumers/src/luggage_planning/luggage_planning/hardware_place_planning.py
- /tmp/elfin-occ-structure-optimize/src/luggage_perception/luggage_perception/cargo_map_query_adapter.py
