# T04 逐形状距离下界的离线对照

判定为 **PASS**。选用普通包围盒配合运动下界。T04 只运行旁路工具，在线求解保持父版路径。下表各项取五轮中位数，表示同一批已知状态中的测距成本，无法直接推算在线耗时。

## 回放与净成本

|样本|每轮状态|原精确次数|普通盒证明|普通盒构建和计算 ms|净可省 FCL ms|普通盒含回退 ms|分块含回退 ms|分块更快轮数|
|---|---:|---:|---:|---:|---:|---:|---:|---:|
|inputs03_seed0|5130|962|5111|20.715|1666.814|51.458|31.082|5/5|
|A2_seed0|9298|1494|9270|33.622|3028.078|78.709|52.741|5/5|
|B2_seed0|8044|1223|8044|25.798|3235.574|25.798|46.666|0/5|

逐点实测全精确查询。只计父版原来要查而新证明能省掉的时间，再扣除父版曾跳过而新证明须回退的查询时间。下界费用包含阶段初始化和记录精确距离，单独扣除导出全部形状结果的诊断工作。A2、B2 的普通盒费用均小于可省净额。分块将 A2 的回退从 28 降至 0，B2 原本已全覆盖，增加分块后反而变慢。统一采用普通盒，保留精确回退。

两个版本的全精确模式以及原有有界模式分别逐点相同。五轮均按 T03 的 5,130、9,298 和 8,044 个状态回放，涉及 112,360 个状态和每策略 6,039,530 个形状对。每对几何项和合并下界均不得高于原精确距离，零超界、零漏对、零误放行。空载和释放后各 48 对，带载 58 对。

普通盒按形状选择几何项或运动项。每轮运动项共 8679 次。每阶段的键、几何项、最终下界、来源、实际精确耗时见 [第一轮](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T04/attempt01/candidate/T3/proof1) 至 [第五轮](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T04/attempt01/candidate/T3/proof5)。G 和 M 对应几何和运动，U 和 X 分别代表证据不足和不支持。每个有效下界减去 0.002 m 即相对门槛的余量。汇总及五轮原值见 [pair_bounds.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T04/attempt01/pair_bounds.json)。

## 证明边界与行为控制

只用严格分离轴的正间隙。运动项用最近分离状态的全局最小值作为各对的共同保守起点，逐轴扣除原始关节差乘以半径上界。仅消去共同刚体运动。两项向下舍入，取每对较大值，再取全部对最小值。缺证或低于 2 mm 都必须精确查询。模型、场景、阶段、附件、ACM、关节顺序和阈值共同限制证明的适用范围。

转接件与第三臂杆固定后三轴，前三轴作 27 组扰动，最大相对变换误差 1.37e-15。分块时每片完整纳入一个外包盒，各盒包含共同中心，另用封闭立方体的 27 个内部点验证实体覆盖。两种方法对同一模型覆盖的三角片总数相等。

合成控制 144/144，S20 实际形状 288/288，均含远离、1.9、2.0、2.1 mm、接触和穿入。阈值上因向下舍入而回退是预期行为。另测旋转细长件、近墙、无界形状、跨 ±π、附件更换和损坏缓存。历史 C4 的 9 个负例取原始认证腿和采样索引，两种下界均未放行，精确 FCL 确认负间距。完整 14 条轨迹由 T03 另行复核。详见 [boundary_checks/manifest.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T04/attempt01/boundary_checks/manifest.json)。

## 失败及排查记录

首次实际形状夹具错误假定 FCL 的最近点始终按实参顺序返回。按几何对象标识重排后，复核所有档位。[原失败](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T04/attempt01/dev/physical01)和[修正预演](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T04/attempt01/dev/physical02)均保留。

辅助汇总第一次把进程内新序列化的阶段身份纳入跨轮指纹，触发断言。前两轮对照显示，排除计时后仅该字段变化，见 [dev/bounds_drift.log](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T04/attempt01/dev/bounds_drift.log)。每轮仍核验三阶段身份互异、长度正确，保留每个身份值。跨轮核对原始认证请求 SHA、模型、姿态、阶段及完整证明数值，五轮一致。重算仅涉及汇总，未重复取样。原始请求和证书哈希规则保持不变。

## 在线对照

父版 `6752a35086d49ffc7a1b28d301a0f52eb107c5a2`，候版 `0ad5249c9fd08b15283f93c8bb71cac0846b1835`。构建和取样时两侧工作树均干净。系统 Python、Humble、CPU 10/11、域 224、历史 2.01 m、Atlas 关闭。未进行 cuRobo 对比、部署或 WP-M3 计分。

安装态 CTest 和 pytest 分别通过 parent 2 和 232 项、candidate 3 和 232 项。默认入口预演独立于计时样本。逐输入首测另存，五对交替顺序为父候、候父、父候、候父、父候。最近秩 P95 对五个样本取最大值。每个样本都须在 10 秒内返回，五次全成功的输入还要求候版中位数不超过父版的 1.05 倍。

|入口与输入|父版中位 s|候版中位 s|候版范围 s|候版 P95 s|中位数比|获证 父/候|候版 ≤5 s|最大 RSS MiB 父/候|
|---|---:|---:|---:|---:|---:|---:|---:|---:|
|traditional/inputs03_seed0|3.5624|3.5770|3.5252–3.5881|3.5881|1.0041|5/5|5/5|174.4/174.6|
|traditional/A2_seed0|5.2199|5.1966|5.1279–5.2185|5.2185|0.9955|5/5|0/5|175.3/175.1|
|traditional/B2_seed0|5.2524|5.2518|5.2411–5.2968|5.2968|0.9999|5/5|0/5|175.4/175.3|

端到端计时包括读取请求直至持久化可消费结果。独立复核另计，失败返回不算加速。数据见 [paired_metrics.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T04/attempt01/paired_metrics.json)、[latency_attribution.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T04/attempt01/latency_attribution.json)、[audit_details.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T04/attempt01/audit_details.json)。

## 安全、隔离与证据

S3 配对及首测成功样本的最大连续倾角上界 9.885684°，最小独立工具臂杆间距 44.96146 mm，六段最大采样间隔 9.999855 ms，最大计时闭合误差 0 s。固定 P0-A 验证器，在线距离门槛 2 mm，独立原始有符号间距门槛 0 m。认证请求与响应按原始字节拼接核验 SHA-256。搜索上限 2 GiB，响应上限 40 MiB。

真实运行留存 109 份退出收据，强制退出 0，任务残留 0。故障注入另列。保护清单按文件哈希和时间戳核对，主仓 src 与 install 只检查根 inode 和运行时路径。CPU 负载在启动前采集，外部 GPU 进程仅作旁路观测，不能据此单独归因。

详见 [verification.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T04/attempt01/verification.json)、[identity.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T04/attempt01/identity.json)、[install_integrity_audit.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T04/attempt01/install_integrity_audit.json)、[protected_comparison.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T04/attempt01/protected_comparison.json)、[gpu_coverage.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T04/attempt01/gpu_coverage.json)、[manifest.json](/home/adamliao/work/elfin_humble_ws/docs/status/evidence/planning_cpp_joint_decision_mvp/20261212/five_second/T04/attempt01/manifest.json)。清单 SHA-256 为 `d733add76e4511b0e232a3318cb1b3fbacef13d4cb1fdcdc467e6b95443f38df`。
