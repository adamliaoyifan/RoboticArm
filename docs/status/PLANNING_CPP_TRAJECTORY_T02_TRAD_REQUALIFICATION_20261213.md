# T02 传统入口穿口修复与复测

本轮目标是消除默认入口的箱体穿口越界，在同一套严格接近场景、穿口引导和见证下复核 D14 的接入开销。最终判定为 **PASS**。

此前默认入口把未显式指定求解器解释为空的运动上下文，跳过两档内缩及控制采样见证。现在 `decide` 强制接收运动上下文，仅外部求解器端口可以为空。保留 50 mm、2 mm、原优先位置和居中四种引导。每次搬运都要从外侧到内侧，且所有与平面相交的控制采样包络都必须落在开口内。只验证离散穿口采样，未证明全空间连续扫掠。

## 计时与功能

父版 `8aad21462d4e6591a7a9e279e4dc8848d4100840`，候版 `71156471b6d5214752f5ef62ff51a7cbd71d8251`。构建和取样时两侧工作树均干净。系统 Python、Humble、CPU 10/11、域 224、历史 2.01 m、Atlas 关闭。未进行 cuRobo 对比、部署或 WP-M3 计分。

安装态 CTest 和 pytest 分别通过 parent 2 和 181 项、candidate 2 和 227 项。默认入口预演独立于计时样本。逐输入首测另存，五对交替顺序为父候、候父、父候、候父、父候。最近秩 P95 对五个样本取最大值。每个样本都须在 10 秒内返回，五次全成功的输入还要求候版中位数不超过父版的 1.05 倍。

|入口与输入|父版中位 s|候版中位 s|候版范围 s|候版 P95 s|中位数比|获证 父/候|候版 ≤5 s|最大 RSS MiB 父/候|
|---|---:|---:|---:|---:|---:|---:|---:|---:|
|default/inputs03_seed0|3.7535|3.8063|3.5403–4.0534|4.0534|1.0141|5/5|5/5|174.5/174.4|
|default/A2_seed0|5.4833|5.5085|5.2065–5.5882|5.5882|1.0046|5/5|0/5|175.2/175.1|
|default/B2_seed0|5.5808|5.5613|5.1618–5.7047|5.7047|0.9965|5/5|0/5|175.1/175.1|
|traditional/inputs03_seed0|3.7499|3.5860|3.5262–3.9338|3.9338|0.9563|5/5|5/5|174.6/174.6|
|traditional/A2_seed0|5.3341|5.1584|5.1373–5.5903|5.5903|0.9671|5/5|0/5|175.2/175.1|
|traditional/B2_seed0|5.3108|5.5280|5.2092–5.6119|5.6119|1.0409|5/5|0/5|175.1/175.1|

端到端计时包括读取请求直至持久化可消费结果。独立复核另计，失败返回不算加速。数据见 [paired_metrics.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T02_trad/attempt05/paired_metrics.json)、[latency_attribution.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T02_trad/attempt05/latency_attribution.json)、[audit_details.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T02_trad/attempt05/audit_details.json)。

## 端点、穿口和夹具

60 次配对在线合计 291.38 s，含启动、退出及离线复核的命令合计 1542.30 s。另有启动前等待 797.23 s。等待和独立复查不计入在线时限。详见 [wait_accounting.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T02_trad/attempt05/wait_accounting.json)。

|输入|旧默认最小余量 mm|修复后两入口 mm|交面采样数|
|---|---:|---:|---:|
|inputs03_seed0|-0.3199|49.6396|553|
|A2_seed0|-0.5177|49.3665|619|
|B2_seed0|-0.5070|49.5109|778|

独立 FK 由实发请求的关节采样、附件和开口变换复算。两入口与此前显式样本逐点一致。窄口负例在余量 -0.3166 mm 时拒绝且未发证。旧 T01 的抓取和前三个端点保留，穿口端点按安全修复改变。新默认与显式的 14 组输入、抓取顺序、首个求解前预筛端点完全相同。27 项原夹具控制保留，四个接触提案截止负例均未调用认证。

|D14|默认 s|显式 s|获证|穿口余量 mm|独立间距 mm|连续倾角上界 °|
|---|---:|---:|---|---:|---:|---:|
|A01|4.3532|4.1059|是|1.3997|64.3416|9.96696|
|A02|4.4218|4.1986|是|49.3665|44.9615|9.88568|
|A03|4.5077|4.1847|是|49.5894|44.9615|9.89503|
|A04|4.4585|4.1443|是|49.6357|64.3416|9.80507|
|A05|4.3010|4.4625|是|49.6310|44.9947|9.96850|
|A06|4.5154|4.5380|是|49.5818|44.9615|9.73376|
|A07|4.2343|4.2326|是|49.3327|43.1615|9.96520|
|A08|4.2777|4.2213|是|49.3417|44.9947|9.93979|
|A09|4.4633|4.4376|是|49.3542|44.9615|9.88121|
|A10|5.3325|5.2951|是|49.6092|41.1273|9.68512|
|B01|4.8245|4.6902|是|49.5015|64.3416|9.99129|
|B02|5.8036|5.7961|截止|未评估|未评估|未评估|
|B03|4.2743|4.2173|是|49.5268|64.3416|9.70844|
|B05|5.7464|5.7929|截止|未评估|未评估|未评估|

B02、B05 在本次预算内未获证。14 例是独立空舱夹具，不能据此推断连续多箱完成率。详见 [opening_regression.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T02_trad/attempt05/opening_regression.json)、[size_bridge.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T02_trad/attempt05/size_bridge.json)、[endpoint_and_crossing.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T02_trad/attempt05/endpoint_and_crossing.json)、[contact_deadline_controls.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T02_trad/attempt05/contact_deadline_controls.json)、[D4_baseline.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T02_trad/attempt05/D4_baseline.json)。

## 失败保留与复测理由

第一次尝试发现默认穿口负余量。第二次父版 B2 在第 4 段采样检查时耗尽搜索时间。测试脚本原来在等待过久后强制启动，第三次起取消该条件。第三次 60/60 获证，默认 inputs03、B2 的中位数比为 1.07147、1.08980，超过 1.05。两侧核心库与 CLI 代码段哈希相同，在线检查分别多出 0.170、0.347 秒。启动负载与运行期外部任务分布不同，未证明全部增量来自外部任务。第四次两侧代码不变，启动前 CPU 10、11、26、27 合计占用上限从 120% 调到 60%，每项低于 40%。第四次 60/60 获证，默认 inputs03 的中位数比为 1.05849，超出允许值约 30 毫秒。第五次保持代码和全部 5 对不变，使用固定的启动负载窗口（每线程低于 25%，四线程总忙率低于 65%，全机 CPU 平均低于 10%。预演前曾以四线程 40% 和全机 8.5% 做启动探测，连续 356 个窗口均未准入，故重新选择上述条件。启动探测未消耗计时样本），允许外部 GPU 使用。显式传统入口最后四个独立 D14 样本启动前，B01 已等待 764.24 秒，未启动任何 B 组请求。仅这四例改为相关线程各低于 35%、四线程合计低于 100%，取消整机忙率要求。恢复驱动第一次检查路径类型错误，在启动前退出。修正后核对原身份、前十条收据和未消费的四项，顺序续跑。见 [final/scheduler_resume.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T02_trad/attempt05/final/scheduler_resume.json)、[resume.log](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T02_trad/attempt05/resume.log)、[resume2.log](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T02_trad/attempt05/resume2.log)。所有结果原样保留，未删除慢样本或拼接配对。复测不改变此前各轮的独立判定。

历史证据见 [attempt01](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T02_trad/attempt01/manifest.json)、[attempt02](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T02_trad/attempt02/manifest.json)、[attempt03](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T02_trad/attempt03/manifest.json)、[attempt04](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T02_trad/attempt04/manifest.json)。

## 安全、隔离与证据

S3 配对及首测成功样本的最大连续倾角上界 9.885684°，最小独立工具臂杆间距 44.96146 mm，六段最大采样间隔 9.999855 ms，最大计时闭合误差 0 s。固定 P0-A 验证器，在线距离门槛 2 mm，独立原始有符号间距门槛 0 m。认证请求与响应按原始字节拼接核验 SHA-256。搜索上限 2 GiB，响应上限 40 MiB。

真实运行留存 288 份退出收据，强制退出 0，任务残留 0。故障注入另列。保护清单按文件哈希和时间戳核对，主仓 src 与 install 只检查根 inode 和运行时路径。CPU 负载在启动前采集，外部 GPU 进程仅作旁路观测，不能据此单独归因。

详见 [verification.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T02_trad/attempt05/verification.json)、[identity.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T02_trad/attempt05/identity.json)、[install_integrity_audit.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T02_trad/attempt05/install_integrity_audit.json)、[protected_comparison.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T02_trad/attempt05/protected_comparison.json)、[gpu_coverage.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T02_trad/attempt05/gpu_coverage.json)、[manifest.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T02_trad/attempt05/manifest.json)。清单 SHA-256 为 `c35e21e67af2d77b36643ed96767df953be21378f88666935f730645ba92f8e7`。
