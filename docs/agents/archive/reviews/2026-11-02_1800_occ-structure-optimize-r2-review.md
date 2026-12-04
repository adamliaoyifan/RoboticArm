# 2026-11-02 -- OCC 结构优化 R2 复审

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

结构方案认可；验收条款仍需有限修订，整体维持 request_changes / dispatch_ready=false。无需推翻R2或再扩大重构范围。旧版已正确标记superseded。本次仅复审，不授权实施。

## Decisions

1. **ROS1删除范围接受。** 删除指定参考节点、确认为其独占的mapper方法、active_loading.launch节点块；保留ROS2节点、安装入口、其他参考节点与仍有用途的计算方法。仅删除引入的新孤儿helper/参数可按引用清单处理，不扩展成全仓ROS1清理。include该launch的旧入口同步明确货图能力已退役即可，不必重构它们。
2. **1.10倍可作为局部回归预算，不直接接受当前测量程序。** 两种尺寸×空图/箱体、30次样本足够作有限重构检查，不证明实机性能或概率可靠性。必须明确输入几何和种子、A/B顺序、峰值窗口、时间与采集开销边界和聚合方式，见下文。
3. **store边界接受，不要求写死更多模块。** 仅抽值类型与纯投影，store保留事务锁、状态及顺序。无需额外设计确认对象或新的转发层。纯投影允许显式附加参数：v1需要geometry_descriptor，v2需要scene_revision/request_id，committed需要frame/container_in_world；由store传入并保持现有复制隔离。不能为了“只收snapshot”偷改快照schema或从helper回读store。

## Required bounded amendments

### R2-1：区分生产基线保持与标量数学对照

R2阶段2要求与标量参考一致，同时包含非零yaw。基线真实运行原test_with_yaw_grid_near_exact的fixture，但将第一侧真正设置_vectorized=False后，得到3个grid差异；snapshot_state还显示source、sensor_values、sensor_seen、occupancy_values不同。旧测试的双方实际都是向量化，所以原测试通过不能证明标量完全一致。

必须改成：新产品对固定基线**生产向量化路径**逐步比较完整状态、delta及合同，是行为保持主门；标量对照仅在已证明等价的输入域要求完全相同。已知边界差异使用冻结具体输入和差异位置/值单列，不接受笼统“允许N个不同体素”，也不在结构整理中顺手改变生产几何舍入。新出现/扩大差异应阻断对应阶段。

depth_view的hull裁剪、terminal band和采样相位不能直接用普通integrate_points的标量参考代替。保留基线depth_view独立进程/冻结序列作为这条入口的对照；reference不得通过修改后的_batch_miss_update重算期望。

### R2-2：把小规模性能门的测量定义补齐

建议保留现有4组和每侧3预热+30计分，不增加大型campaign，但在产品修改前冻结可执行benchmark和fixture：箱体center/size/yaw/标签、实际nx/ny/nz断言、种子值、解释器/NumPy版本、代码SHA和dirty-state。记录每次wall_ns和峰值。

时间测量关闭tracemalloc；内存单独测，不用采集开启时的时间代签运行时间。A/B为同环境、同输入、隔离状态，组内15次AB+15次BA，明确GC策略，不能先跑完A再跑B而忽略预热/漂移。每次内存测量从无前次结果留存的窗口开始，重置peak并减去起点current；临时数组与返回值都计入，输入地图不计入；保留结果直到读完峰值再释放。

四组逐组AND，不跨组平均：P95使用第ceil(.95*30)=29个排序样本；内存使用30次窗口增量峰值的max；两项新/旧均≤1.10，基线零/缺样/非有限值不得算通过。tracemalloc需用一次已知NumPy分配探针验证本环境能捕获关注的buffer；否则资源项not_evaluated，不能推断峰值没有增长，也不将其称进程RSS门。

用冻结的A/A对照检查同一实现能否满足相同程序；若噪声已跨1.10，记录测量资格不足并停止性能判定，不把健康实现判退、也不挑最好的一轮。这个门度量四个固定fixture的有限回归预算，不推断每次调用成功概率或实机表现。

### R2-3：先冻结验证资产再动产品

R2的序列覆盖清单已经足够，本轮不再扩展场景。但“例如测试支持模块”“固定种子”还不是可执行生成程序。建议明确一个准备提交：只新增参考/fixture/生成器、基线输出、benchmark和命令说明，不改产品；固定具体参数、序列步数、精确文件名、hash和证据目录。基线源a34472d0与工具提交分别登记，验收不把有新工具文件等同于产品污染。产物不可覆盖，各阶段只消费同一份冻结对照。

阶段1“现有ROS2节点测试能导入”需给出确切测试及ROS环境；列出的14文件命令本身不能证明节点安装/导入正常。没有可用ROS依赖时该项记not_evaluated，不能靠源码存在或skip当通过。纯删除不必跑全套表面oracle，但至少保留既有mapper/节点相关回归与调用清单。

这是派发前验收资产准备条件，不是要求先完成产品重构，也不需要新增多层任务或重跑O5–O9。

## Verification

固定基线HEAD仍为a34472d0；核对R2全文、原线程、旧计划superseded、store投影真实参数、yaw测试和ROS1 launch入口。独立运行一次真实标量/向量化诊断，随后增加捕获并确定性重放保存原始输入、初始状态、双方最终状态、差异索引、版本和环境。未修改产品、未跑完整验收或仿真。

重放方法：读取下述JSON的config创建两个CargoVolumeMapper，用cloud/rays/origin分别调用integrate_points(...,_vectorized=False/True)，通过基线test_fusion_vectorization_oracle.snapshot_state提取状态逐字段对照。JSON保存原始点，重放不依赖随机数版本。

## Pointers

- docs/plans/OCC_STRUCTURE_OPTIMIZE_R2_20261102.md
- docs/agents/discuss/2026-11-02_1744_occ-structure-optimize-review.md
- docs/status/evidence/occ_structure_review_20261102/yaw_scalar_vectorized.json
- docs/agents/reviews/2026-11-02_1747_occ-structure-optimize-review.md
- a34472d0682f35172d1fc80a0cfb654a0b8ddc16
