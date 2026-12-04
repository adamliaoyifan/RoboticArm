# 2026-11-05 -- 双后端比较遗留项统一清单

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

本清单统合 run793 的全部冻结验收领域，替代零散追加返修范围。依据仍为 aae3ef94 的 G3 合同；既有结构整理与 OctoMap reset 验收不重开。已确认指代码/原账本直接证明；待核指当前证据不足以背书，不等于产品错误。静态检查不是对全部原始载荷的穷尽认证，不承诺工具实现不存在未知缺陷；后续发现须归入以下已有条目与合同，不另设门。

## Open items

| ID / 合同 | 状态与遗留问题 | 一次性关闭要求 | 数据处理 |
|---|---|---|---|
| R01 C0/C8 版本与封存 | 已确认正式 judge 依赖外部 /tmp/prep，信任 FREEZE.problems；freeze 安装 hash 来自 manifest 记录，不是当场逐项复算。实际运行载荷是否齐备仍待核。 | 从明确归档根解析 G/O/C'/T、输入、配置、安装和 driver；验证实际载荷、冻结记录、运行时版本一致及产品 dirty 规则。历史 G 基线与工具 HEAD 分开记录；不凭工具提交号认定产品已改。缺件具名，不以当前文件替代历史文件。 | 先离线哈希复核；无法恢复的历史证明标缺失。 |
| R02 C0/C3 输入与等工作量 | 待核：396 帧有 hash 不等于满足光学坐标有效点、TF、射线与 profile 合同。 | 逐组合核对 30k/100k 是 finite 且 optical Z [0.52,6] 过滤后的端点数、非复制凑点；源/生成参数/重复帧明确；G/O 使用相同转换后输入，保留穿越 hull 射线；实际过滤/射线计数和 DEPLOY 解析参数具名；构造默认配置不得标实机部署效果。 | 能由输入/配置恢复的离线完成；缺运行计数的指标标未评或受影响补采。 |
| R03 C1/C8 正式判官 | 已确认负例只测 helper，正式 judge 多个 gate 依据行数/存在性给 PASS。 | 原有 15 类坏工件及正常控制走同一正式磁盘入口；实际核对 ID、截止、页、身份、候选、哈希、资源、退出码、锁和失败捕获；run793 的已知错误必须被拒绝。不能只强化自测而正式路径仍绕过。 | 不需产品评分；新工具、新判定目录。 |
| R04 C2/C5 G 产品能力 | 已披露缺 reset-validity，C 拒绝地图。 | 另立产品实现任务，真实发布/消费 validity；reset 关闭旧身份、恢复需新地图与机器人样本；禁止适配器伪造。冻结新 G 版本，再闭合依赖的共同消费者与 B2。 | 原 a4ac889e 的 BLOCKED 保留，新产品不回填旧版本结果。 |
| R05 C2 兼容覆盖 | 已确认 compat.py 的 wrong_units、reset_old_epoch 直接 pass=True；恢复用 parser接受 OR 无error即可通过；unknown 检查只检查 unknown 字符串不等于 free；ROS O 行为 PASS 写在代码中，而非从具名证据判定。 | 按冻结 active consumer 清单逐消费者、逐后端10状态，将真实消费/授权/拒绝和证据绑定；wrong units 的具体拒绝位置明确，不能要求 parser 越权承担所有职责，也不能把发现无门当 PASS；reset 包含实际状态跃迁，不能以重建 surface 替代。 | 重用已有真实证据；缺的有限行为 case 补验证，不重跑长稳。 |
| R06 C4 公共查询正确性与计时 | 已确认 G full_query 在 release 后才作重复校验，计时未包含此校验；O 在窗口内拼接序列，双方转换/校验边界需统一。现有页数/hash 不能自行证明完整 ROI/正确状态。 | 按合同包含 acquire、surface、全 hull ROI、解码转换校验及 release；验证同 snapshot/cursor、无漏页/重格、状态和身份一致，visible 为真实目标输入覆盖。计时不能只因操作同名就判可比。 | 有原载荷/时刻则离线核；缺校验耗时不能推算补造，受影响时间需补采或未评。 |
| R07 C3 测量资格 | 已确认 score.run_qualification 只运行同后端两块；未发现约定30对 trace ON/OFF 的执行实现，rehearse 仅注释承诺。update_visible_valid 未写入却使用 all(empty) 检查样本量。 | G/G、O/O 的两个块分别30有效，visible 独立计数；原定30对15/15 ON/OFF、P95≤1.10且事实不变；资格绑定确切 T/profile。无 trace 资格只能 instrumented_diagnostic，不能宣布后端速度排名。 | 同后端已保存数据先复算；缺失的开销资格需实际测量，不能以旧结构验收代替。 |
| R08 C4/C5/C6 请求账本与截止 | 已确认 B2 更新/可见/RPC分别另起30s，RPC重试还有独立30s等待；STALE反馈会改 request.expected_map_revision；update失败 continue 不进入链结果。B3超窗仍发送。 | 所有 expected ID 均有唯一真实终态；整链一次绝对30s且重试不延长；失败/NOT_SENT不从分母删除；晚响应另列，不能改判OK。请求绑定本次输入，不能改追旧地图来获得成功。资源保护下未发请求与实际RESOURCE_LIMIT分开。 | 从原始时钟恢复真实终态；缺ID/时刻明确缺失，禁止虚构。 |
| R09 C5 候选与无解判官 | 已确认 b_ros 只落 candidates 数量，无完整候选姿态/体积验证；以 reason 包含 NO_ 即归 NO_KNOWN_FREE；失败guard原因随后可被TIMEOUT覆盖。 | 保存并验证每个候选的朝向体积、support/hull/occupied/unknown及policy；NO_KNOWN_FREE须按真实原因分类，不用字符串模糊匹配；确认每个hull均有测量地图正例及负例。现报告cuboid全无解不是正例证明。 | 如另有完整响应先复用；仅有数量不能补出候选，相关正确性未评或补有限链路。 |
| R10 C6 B3发送器 | 已确认串行执行，不限制120s发起/150s排空；O同offset排序可能先查空图，示例NO_DATA被笼统ERROR记录。 | 非计分预演落实独立绝对发送、同刻次序明确、目标已提交连续前缀、30s/150s截止、NOT_SENT与晚响应；两流各自全部发送且lateness P95≤20ms/max≤50ms才具发送资格。吞吐必须窗内300/240有效终态，不能借排空伪达标。 | 旧B3只能串行诊断；目标负载必须新T下补采或维持NOT_EVALUATED。 |
| R11 C7 统计 | 已确认B3 P95错用actual−t0、窗内数按send、排空无上限；O缺window_start；B2仅合并两探测箱的延迟统计，按箱只计终态。 | 按冻结公式分组/后端/操作/探测箱计数；每指标nvalid≥30方报P95；median/nearest-rank、ns整数、失败分母、比值方向和资格全部复算；B3两流各自lateness、terminal窗内吞吐及Q轨迹。未知值不能显示0，不跨组汇总成算法加速比。 | 原始字段充分则离线重算；不足明确NOT_EVALUATED。 |
| R12 C7 CPU/内存/资源保护 | 已确认resources只累加存活进程相邻tick CPU，未见退出子进程rusage补账；部分PID PSS可读时仍输出部分sum，而非标完整性。具体影响待核。 | PID+starttime计费表、退出进程补账且不双计；100ms同刻RSS/PSS和缺测覆盖；各阶段wall/CPU来源明确；2GiB连续3tick保护有原记录；B3总CPU不拆冒充更新/查询独立成本。 | 原资源日志能恢复则复算，否则只对缺失资源指标未评，不推翻已证实保护触发。 |
| R13 C8 失败归档与重放 | 已确认replay_case只按可能跨组重复的case_id取首命中，最终只比较state、不比较失败原因；验证输入hash但未验证完整T/安装。失败dump完整性待核。 | run/group/backend/block/request唯一定位；验证版本和载荷，重放达到相同失败类别，旧期望只读；按原T2合同保留阶段输入/地图/查询/消费者/判官的重放材料及窗口、capture health。仅有hash或计数不代替载荷。 | 不覆盖旧run；缺失且无法补救的历史失败标INCOMPLETE_EVIDENCE，不编造补齐。 |
| R14 C2/C8 共同集成与表述 | 确定未完成：G BLOCKED、双侧B2未闭合；C'修复尚在工具侧，生产装配与适配冲突未验。 | 四栏结论分开；O只声明已实际验证的离线ROS/solver链；共同独立分支纳入明确C'修复及新G版本，明确接口/启动依赖，完成受影响回归和最终集成候选。 | 比较先完成可比性与能力闭合，再集成；不合master，不提前承诺实机结论。 |

## Execution order and boundaries

1. 工具返修包 R01–R03、R06–R13 一次处理，先非计分行为预演和正式判官变异测试。统一对旧run793离线出修正版结论，列明哪些指标可恢复、哪些不能；不逐条修完便开始评分。
2. G 产品包 R04 独立实现/提交/冻结；R05与R09所需共同消费者证据在依赖满足后闭合。不得为测量修复混改冻结产品。
3. 新T冻结后只补无法恢复的受影响测量：B3明确需要；B1/B2/资格按R06–R09及R11–R13证据缺口决定。预算沿原合同；不自动继承“修后必可全量复用”，也不预先要求全部重跑。
4. R14共同集成另立有确切版本的任务；master提交压缩/合并策略在集成候选形成后处理，当前不重写共享历史。Gazebo、实机性能和生产迁移仍为后续阶段。

每项关闭必须有实际证据指针及判官结果；无法关闭可具名 BLOCKED/NOT_EVALUATED/INCOMPLETE_EVIDENCE，但不算比较全部通过。本清单是返修范围，不是已领取派发；本次没有启动Claude或重新评分。

## Verification

只读审查15f56d73下compat、worker_g、o_driver、b_ros、score、statsig、judge、negatives、freeze、resources、replay_cmd及既有报告；沿用前次原账本抽查。未执行产品、仿真或新测量；未将待核事项宣称已证实的产品错误。

## Pointers

- docs/plans/OCC_DUAL_BACKEND_DATA_ACCEPTANCE_G3_20261104.md
- docs/agents/reviews/2026-11-05_1413_occ-compare-result-review.md
- docs/agents/discuss/2026-11-04_2200_occ-dual-backend-compare-claude-g3.md
- docs/status/evidence/occ_dual_backend_compare_20261104/run793/FINAL_REPORT.md
- /tmp/elfin-occ-compare-g3/scripts/occ_compare_g3/
- 15f56d73fc48ae1e6b3d5a56d921996d71467211
