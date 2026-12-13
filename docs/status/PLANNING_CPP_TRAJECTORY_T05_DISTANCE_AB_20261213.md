# T05 传统端在线距离下界对照

本轮 **PASS**。S3 和 D4 共七个输入，候版 35/35 获证，35/35 在 5 秒内返回，最慢 3.5116 秒。D14 单独复核从父版 12/14 到候版 14/14。测试只覆盖冻结的离线单箱任务，未评估累计装箱、全局最优性或实机执行。等待操作者复核，未合入主线，未开始 X05。

## 效果与判定

父版 `c11b09483c4ec877e94edf2afa017b4e3423cb9c`，候版 `90f5a734f746a324dec83bb99ce60642eefa3faa`。构建和取样时两侧工作树均干净。系统 Python、Humble、CPU 10/11、域 224、历史 2.01 m、Atlas 关闭。未进行 cuRobo 对比、部署或 WP-M3 计分。

安装态 CTest 和 pytest 分别通过 parent 3 和 232 项、candidate 3 和 232 项。默认入口预演独立于计时样本。逐输入首测另存，五对交替顺序为父候、候父、父候、候父、父候。最近秩 P95 对五个样本取最大值。每个样本都须在 10 秒内返回，五次全成功的输入还要求候版中位数不超过父版的 1.05 倍。

|入口与输入|父版中位 s|候版中位 s|候版范围 s|候版 P95 s|中位数比|获证 父/候|候版 ≤5 s|最大 RSS MiB 父/候|
|---|---:|---:|---:|---:|---:|---:|---:|---:|
|traditional/inputs03_seed0|3.4910|1.7840|1.7675–1.7980|1.7980|0.5110|5/5|5/5|174.9/174.6|
|traditional/A2_seed0|5.1291|2.0445|2.0236–2.0733|2.0733|0.3986|5/5|5/5|175.1/175.0|
|traditional/B2_seed0|5.1674|1.9849|1.9702–2.0454|2.0454|0.3841|5/5|5/5|175.1/175.1|
|traditional/A01|4.0215|1.8520|1.8233–1.8955|1.8955|0.4605|5/5|5/5|174.6/174.6|
|traditional/A10|4.8512|2.7870|2.7602–2.8538|2.8538|0.5745|5/5|5/5|175.4/175.5|
|traditional/B01|4.3234|1.9133|1.8972–2.3982|2.3982|0.4426|5/5|5/5|174.9/174.6|
|traditional/B05|未评估|3.4472|3.4193–3.5116|3.5116|未评估|0/5|5/5|163.5/174.6|

端到端计时包括读取请求直至持久化可消费结果。独立复核另计，失败返回不算加速。数据见 [paired_metrics.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T05/attempt01/paired_metrics.json)、[latency_attribution.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T05/attempt01/latency_attribution.json)、[audit_details.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T05/attempt01/audit_details.json)。

每项各 5 对。相同输入的首个绑定全部一致。六个共同成功输入的布局、抓取偏移、端点、几何路径、控制样本、原生判定、独立距离和倾角语义摘要逐项一致。B05 父版五次均在搜索时限结束时未获证，候版 5/5 获证。按恢复记录，延迟比为 not_evaluated。分类器的 partial_success 分组包含这种两侧成功数不同的情形，逐侧均无部分成功。

|输入与指标|父版中位 s|候版中位 s|降低|同向|配对收益中位 s|配对 MAD s|
|---|---:|---:|---:|---:|---:|---:|
|inputs03_seed0 在线检查|1.95271|0.21283|89.10%|5/5|1.74003|0.01195|
|inputs03_seed0 端到端|3.49098|1.78403|48.90%|5/5|1.72348|0.01925|
|A2_seed0 在线检查|3.40476|0.34128|89.98%|5/5|3.06079|0.00557|
|A2_seed0 端到端|5.12907|2.04454|60.14%|5/5|3.09484|0.01467|
|B2_seed0 在线检查|3.45318|0.26729|92.26%|5/5|3.18815|0.00241|
|B2_seed0 端到端|5.16740|1.98487|61.59%|5/5|3.18749|0.00212|
|A01 在线检查|2.34927|0.19943|91.51%|5/5|2.14984|0.00257|
|A01 端到端|4.02150|1.85199|53.95%|5/5|2.17463|0.02249|
|A10 在线检查|3.13533|1.07511|65.71%|5/5|2.05296|0.02439|
|A10 端到端|4.85124|2.78702|42.55%|5/5|2.05349|0.01864|
|B01 在线检查|2.61548|0.20655|92.10%|5/5|2.40893|0.01893|
|B01 端到端|4.32336|1.91331|55.74%|5/5|2.40535|0.01548|

A2、B2 的在线检查均超过 15% 硬门和 25% 设计目标，两例整链均加快。配对收益取每对父版减候版，MAD 是这些差值对中位数的绝对偏差中位数。降幅单独按两侧中位数之比计算。每项只有 5 对，不能外推长期可靠率。详见 [distance_ab.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T05/attempt01/distance_ab.json)。

## 测距机制和逐点复核

影子内核采用 T04 普通外包盒。每个阶段首个有界路径查询强制精确。以后每对取几何分离和保守运动两项中更强者，所有参与形状均达 2 mm 才跳过本次有符号自距离调用。首次、安全余量不足或证明缺失时都查 FCL。端点预筛保留原运动界并独立记账。世界和布尔碰撞、容差复查、固定 P0-A 六段认证与独立审计均保留。

显式精确查询绕过证明缓存。新场景、阶段、附件或 ACM 替换都会重新建所有者或重置其状态。非 2 mm 的有界请求清空缓存，多附件路径走精确查询。测试逐字段改变证明身份、关节次序和阈值，注入非有限值与无效距离。计时可开关，阶段分类始终生效。

|证据|阶段|待测|精确|证明|证明命中率|
|---|---|---:|---:|---:|---:|
|T3 父版|geometry|1146|1096|50|4.363%|
|T3 父版|timed|21326|2583|18743|87.888%|
|T3 候版|geometry|1146|31|1115|97.295%|
|T3 候版|timed|21326|25|21301|99.883%|
|S3 候版插桩|endpoint|40|40|0|0.000%|
|S3 候版插桩|geometry|1151|36|1115|96.872%|
|S3 候版插桩|timed|21600|28|21572|99.870%|

T3 逐点比对 22,472 个状态，精确结果相同，候版未高估任何间距，判定和容差复查零漂移。每一组均满足精确加证明等于待测总数。T3 对每段按几何和控制点顺序回放，S3 插桩另含求解中间查询，插桩仅用于计数。见 [T3_comparison.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T05/attempt01/T3_comparison.json)、[probe_ledger.jsonl](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T05/attempt01/probe_ledger.jsonl)。

底座负例使用历史第 67/91 步的实际六轴关节值和同一抓取的带载场景。该步命中自距离证明后仍被世界碰撞拒绝，精确模式也拒绝。将底座沿 x 移开 5 m 后两者均通过。原底座上越障修复轨迹的六段和穿口复核通过。见 [原位](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T05/attempt01/candidate/pytest/test_lift_until_clear_then_des0/original/step67.json)、[移开](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T05/attempt01/candidate/pytest/test_lift_until_clear_then_des0/moved/step67.json)。

## D14 独立空舱逐箱验证

每侧每个尺寸仅一次。保持 T01 已获证的 12 项，并核对两侧共同成功的完整运动语义。不能据此推断连续装箱完成率。

|箱型|尺寸 mm|父版 s|候版 s|候版独立最小间距 mm|倾角上界 °|
|---|---|---:|---:|---:|---:|
|A01|523 × 337 × 226|4.0055|1.8317|64.342|9.967|
|A02|567 × 319 × 277|4.0837|1.8771|44.962|9.886|
|A03|564 × 354 × 310|4.1464|1.9401|44.962|9.895|
|A04|526 × 391 × 236|4.0821|1.8004|64.342|9.805|
|A05|412 × 389 × 266|3.9618|1.8853|44.995|9.968|
|A06|455 × 386 × 236|4.1174|1.9026|44.962|9.734|
|A07|474 × 374 × 302|3.8791|1.8870|43.161|9.965|
|A08|467 × 390 × 274|3.9516|1.9082|44.995|9.940|
|A09|560 × 405 × 232|4.1440|1.9041|44.962|9.881|
|A10|554 × 352 × 323|4.8441|2.7603|41.127|9.685|
|B01|450 × 730 × 300|4.2923|1.8910|64.342|9.991|
|B02|420 × 680 × 270|5.7854 未获证|5.9014|64.342|9.621|
|B03|400 × 630 × 250|3.8792|1.8551|64.342|9.708|
|B05|370 × 580 × 240|5.7528 未获证|3.4446|64.342|9.669|

父版 12/14 在 5 秒内获证。未获证项为 B02 SEARCH_DEADLINE、B05 SEARCH_DEADLINE。

候版 13/14 在 5 秒内获证。14 项均获证。

完整输入、各阶段耗时、退出状态、RSS 和未获证阶段见 [D14.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T05/attempt01/D14.json)。

B02 尺寸为 420 × 680 × 270 mm，单次 5.9014 秒。在线检查 4.0180 秒，占 68.1%，固定原生认证 RPC 0.6339 秒。257 次尝试中，242 次在穿口或放置入口探测失败，分为场景碰撞 114 次、达到迭代上限 71 次、工具臂杆间距不足 57 次。另有 14 次止于搬运求解，其中间距不足 11 次，场景碰撞 3 次。最终 1 次获证。父版用尽时间时共尝试 164 次。次数无法直接换算成各阶段耗时，本轮未在 B02 开计时探针。见 [D14_tail.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T05/attempt01/D14_tail.json)。

D14 表中的既有引导路径沿用 T02，逐箱验证了与 T02 同一入口首次进入求解前的探测记录。T01 的旧入口在部分箱型上的穿口引导不同，保留其差异字段。

## 保留的失败与分析限制

父版首次预演两个子任务均通过。服务重启后外层日志管道退出 141，保留在 [dev/interrupted](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T05/attempt01/dev/interrupted)。冻结前仅重做预演，未重复任何性能样本。

候版首次控制 231/232。仅改变 J4 没能触发要求的外盒重叠，改为依次验证三根腕轴。A2 第 4510 个索引上 J5 增加 0.020 rad 后出现外盒重叠，实际 FCL 允许，已证明精确回退不会误拒。见 [dev/failed_controls01/candidate/pytest.xml](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T05/attempt01/dev/failed_controls01/candidate/pytest.xml)、[dev/overlap02/subset.log](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T05/attempt01/dev/overlap02/subset.log) 和 [candidate/pytest.xml](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T05/attempt01/candidate/pytest.xml)。

父版 B05 的 SEARCH_DEADLINE 也会发布完成收据。原 trajectory_ledger 把所有带 completion 的记录送入证书解析，预检查报 model_sha256 缺失，见 [dev/check_first.log](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T05/attempt01/dev/check_first.log)。本轮证据适配器按完成记录类型分别核对，全部成功仍走已安装的证书校验。仅接受 B05 的特定无证失败，核对原始场景、时钟、失败状态、无证书和无成功载荷。原通用脚本尚未改动，重算使用 [final/receipts.py](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T05/attempt01/final/receipts.py)。

## 安全、隔离与证据

配对及首测成功样本的最大连续倾角上界 9.991290°，最小独立工具臂杆间距 41.12726 mm，六段最大采样间隔 9.999855 ms，最大计时闭合误差 4.44e-16 s。固定 P0-A 验证器，在线距离门槛 2 mm，独立原始有符号间距门槛 0 m。认证请求与响应按原始字节拼接核验 SHA-256。搜索上限 2 GiB，响应上限 40 MiB。

真实运行留存 326 份退出收据，强制退出 0，任务残留 0。故障注入另列。保护清单按文件哈希和时间戳核对，主仓 src 与 install 只检查根 inode 和运行时路径。CPU 负载在启动前采集，外部 GPU 进程仅作旁路观测，不能据此单独归因。

详见 [verification.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T05/attempt01/verification.json)、[identity.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T05/attempt01/identity.json)、[install_integrity_audit.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T05/attempt01/install_integrity_audit.json)、[protected_comparison.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T05/attempt01/protected_comparison.json)、[gpu_coverage.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T05/attempt01/gpu_coverage.json)、[manifest.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T05/attempt01/manifest.json)。清单 SHA-256 为 `6ae4f3804b69875febe92bcd3fc24fbab2a2413dcbb95e2cfc112fc07b7c3a22`。

含 D4、D14、首测和诊断的全部 100 个获证样本中，最大倾角上界 9.991290°，最小独立间距 41.127258 mm，最大采样间隔 9.999855 ms。
