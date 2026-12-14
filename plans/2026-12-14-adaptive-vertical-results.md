# 自适应垂直规划验证记录

目标是在预装十箱的 ULD 场景逐箱装入 inch20 和 carryon。沿容器 Z 轴选择释放、过口、入位与撤退高度。保持原碰撞判据、单次搜索预算和新鲜观测门槛。当前仅供仿真评审。

## 变更和回退

以 `65c0e5b6` 为起点。前置 `336165e1` 单独收录六份已核对的补丁，未包含主工作区的其他删除。下表按职责列出本地提交。合并评审应包含后续修正，尤其是 `cf0c9602`。

| 单元 | 提交 | 核查重点 |
|---|---|---|
| V0 | dfd09a1c、0b6692db、30f52468、4a5b583f | 冻结输入、六段原生证书、执行和跨箱地图审计 |
| V1 | dc630501、33cd9ac0 | 启动时读取版本化 YAML，拒绝重复字段和策略漂移 |
| V2 | 4c74d7b9、39002f78 | 工具臂预留默认 2 mm，只能增加。水平和垂直额外余量默认 0 |
| V3 | 37616ab6、cf0c9602 | C++ 单预算搜索。默认引导恢复入位 150、撤退 250、相对释放过口 150 mm |
| V4 | a1a460a1、4f18522c | 认证前重建几何，V3 保留选定档，签发锁内再查原截止时间 |
| V5 | a8c6525e | 实测吸附后复验、释放和恢复沿用已签发几何 |
| V6 | 39002f78、f65c013f、a4fc8f3d、27bc686b | 实验配置和受检补扫，最多三次运动 |
| 架构 | 9d8da72d | [引导和坐标](../docs/architecture/cpp_joint_decision.md)、[碰撞规则](../docs/architecture/collision_policy.md)、[仿真接口](../docs/architecture/live_decision.md) |

实验配置为 `scripts/production/config/observed_cpp_vertical.yaml`。它引用安装的 `luggage_planning/config/vertical_adaptive.yaml`。释放候选为 50、15、10 mm，两个新增引导分别在落稳基准上方 10、5 mm 过口，入退相对释放均为 20 mm。配置按米填写。修改后重新安装并重启。切回 `observed_cpp.yaml` 后重启即恢复 50 mm 兼容模式。Atlas 保持禁用。策略摘要、地图来源和原生证书各自承担独立校验。

## 在线结果

下表来自 `33cd9ac0` 的同一安装。G1 至 G3 是原定三轮，G4 是额外复跑。每格按到达顺序记录两箱。prepare 为节点入口到含签发的服务回执时间。外层驱动的准备阶段还包含取箱感知等工作。

| 场景 | 驱动闭环 | 完整审计 | 释放 mm | Prepare 秒 | 认证采样 | 补扫后匹配列 |
|---|---|---|---|---|---|---|
| S | 1/1 | 通过 | 50 | 5.53 | 5250 | 438/475 |
| E | 1/2 | 未通过 | 50 / 50 | 5.38 / 3.34 | 6377 / 5167 | 444/475、162/475 |
| G1 | 2/2 | 通过 | 50 / 15 | 7.12 / 4.49 | 6646 / 7862 | 358/400、439/475 |
| G2 | 2/2 | 证据不完整 | 50 / 15 | 7.04 / 5.43 | 7163 / 7203 | 373/400、431/475 |
| G3 | 2/2 | 通过 | 50 / 15 | 7.06 / 4.35 | 6834 / 7903 | 365/400、442/475 |
| G4 | 2/2 | 通过 | 15 / 10 | 7.48 / 4.55 | 7796 / 4279 | 370/400、404/475 |

- G 每箱原始六段的逐点复核均为零无效采样。工具臂规划距离下界最低约 2.004 mm，独立穷举得到的实际最小值约 32.58 mm。两者统计口径不同。外层驱动第 11 箱准备阶段用时 10.5–11.2 秒，仍需优化。
- G2 的参考位姿进程退出码为 −11。审计拒收 `REFERENCE_POSE_STREAM_OWNERSHIP`。保留原始分母，完整审计原定 2/3，含补跑 3/4。
- 按 final1-G1 至 G4 的 -physics.json 中 contact_partners 核对，G4 支撑箱顺序由 Base_01、Base_02 变成 Base_02、Base_01。成功路径无须固定右移第 11 箱。G1 的箱顶真值在容器坐标系为 1.310 m，OCC 上沿为 1.330 m。较低释放档仍需计入这 20 mm 的落差。真值仅作离线核对。
- E 第二箱三次补扫后仍低于 285/475。参考末帧倾斜 6.86°、中心高出预计 18.21 mm，原始基线同位置为 6.88°。投影分数无法替代实际覆盖。10 mm 优先的独立对照在第一箱吸附后地图刷新时拒绝，搬运段样本 2459 的雷达支架与占据格 285 冲突。拒绝后未继续搬运。

## 冻结输入和回归

- 固定 trial12 原输入、模型、场景及第 11 箱结果。各箱单独执行，预热一次后各计 20 次。仅计内核和原生复验。基线 336165e1 的第 11 箱 20/20，p95 为 3.907 秒，第 12 箱 0/20。两批自适应回放各自两箱均为 20/20。早期 39002f78 的 adaptive-1、adaptive-2 为 3.185、1.774 秒。33cd9ac0 的 final1-R1、final1-R2 为 3.208、1.809 秒。核对每批 inputs.json 的 prefix 与相应构建回执的 --install-base，回执依次为 base-build-manifest.json、adaptive-build-manifest.json、build-manifest.json。回放当时没有单独记录二进制哈希。并发负载不同，这些数字不能推出整链加速比。
- 兼容模式曾因 C++ 聚合初始化将引导距离置零，导致 A6、B4 超时。修复后独立从头运行 A、B，各 10/10。另从冻结 A7 状态接续，4/4。24 份原始 CDR 摘要、原生结果、控制器采样和独立距离审计均通过。与旧证据可比的 14 步六段轨迹相同。重新签发使后续货物身份标识变化，几何相同。全队列采用当前安装和历史固定数值库。
- 初次委派的回放在共享路径发生并发写入，废弃其汇总。上述结果使用隔离目录，硬性保留历史样本摘要、ROS 域 224 和 CPU 10、11 的校验。

## 可复查的本机资料

证据根目录为工作区 `docs/status/evidence/live_decision/vertical1214/`。原始证据按运行隔离，摘要和回放在 `summary/`。其中 `check_series.py` 检查原生回执，`measure.py` 逐点复核，`physics.py` 对照回放末帧。视频为六段实发控制器指令的变速回放，落稳段插值，省略补扫与回程。离线重跑不启动 Gazebo。

```bash
source scripts/setup/env.sh
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=187
run=(scripts/production/run.sh /usr/bin/python3 -B)
base=/home/adamliao/work/elfin_humble_ws/docs/status/evidence/live_decision
out=$(mktemp -d)
"${run[@]}" scripts/production/verify_vertical.py --case "$base/vertical1214/final1/cases/G1" \
  --expect-boxes 2 --output "$out/audit.json"
"${run[@]}" scripts/production/replay_vertical.py --case "$base/repair-65c0e5b6/cases/trial12" \
  --box-index 2 --profile-config scripts/production/config/observed_cpp_vertical.yaml \
  --repeat 20 --output "$out/box12"
```

## 签发截止与空舱对照

在 `4f18522c` 追加签发锁内超时拒绝。兼容和实验 C++ 路径共用原请求起点和 10 秒上限。构建 19 包、安装检查 396 项、定向测试 381 项均通过。原生认证 10 项、复验 45 项、运动 50 项通过。C++ 四项 CTest 通过。原先两项取箱台中心测试在基线上可复现，按选定场景读取平台坐标后，启动套件 59 项通过。

保持 50 mm 对照档和全部碰撞参数，仅调整顺序为 15、10、50 mm。空舱双箱 `mid1/E` 完整审计通过。实选均为 15 mm，Prepare 5.57、2.71 秒，原生采样 5689、5260，覆盖 431/475、449/475。第二箱末帧倾斜 0.34°、高度偏差 −1.32 mm。每轮均重新感知和规划，不能单独归因于释放间隙。

以下命令由已安装策略派生对照文件。仿真启动时把生成的 `profile.yaml` 传给 `--profile-config`。保留新版配置作为显式选项，未切换默认值。

```bash
source scripts/setup/env.sh
out=$(mktemp -d)
scripts/production/run.sh /usr/bin/python3 -B - "$out" <<'PY'
from pathlib import Path
import sys, yaml
from luggage_planning.joint_operation.vertical_policy import policy_path, load_policy
out = Path(sys.argv[1])
policy = yaml.safe_load(policy_path('builtin_adaptive').read_text())
policy['vertical']['release_gap_candidates_m'] = [0.015, 0.010, 0.050]
path = out / 'vertical.yaml'
path.write_text(yaml.safe_dump(policy, sort_keys=False))
profile = yaml.safe_load(Path('scripts/production/config/observed_cpp_vertical.yaml').read_text())
profile['runtime']['operation_vertical_policy_file'] = str(path)
(out / 'profile.yaml').write_text(yaml.safe_dump(profile, sort_keys=False))
print(out / 'profile.yaml', load_policy(path).digest)
PY
```

## 签发检查后的 G 复测和补扫修复

同一安装 4f18522c 的两种候选顺序都出现释放后无法补扫。以下两轮与上面的 33cd9ac0 分开计数。

| 运行 | 释放间隙 mm | Prepare 秒 | 补扫后匹配列 | 完整闭环 |
|---|---|---|---|---|
| review1/G1，50 优先 | 15、10 | 7.35、6.61 | 368/400、0/475 | 1/2 |
| mid1/G1，15 优先 | 15 | 6.99 | 133/400 | 0/2，第 12 箱未启动 |

受阻箱都已执行六段。各有三个上方视角取得逆解，但直连发生碰撞，RRT-Connect 达到 50,000 次状态检查上限。九个固定视角各两次均无有效逆解。实际补扫运动次数为零。第 12 箱与第 11 箱的末帧倾斜分别为 0.50°、0.51°。这与空舱第二箱倾斜且已做三次补扫的故障不同。

27bc686b 保留首次尝试，若首次从上方接近失败，第二次允许从实际撤退姿态小幅转腕，投影需足以补齐缺口。沿用三次上限、当前场景 IK、连接、原生认证和实测覆盖要求。用 retry_views.py 在两份原始第二次连接请求上验证，安装版各自选中可直连的候选。投影为 384 列和 221 列，缺口为 285 和 107 列。离线检查没有下发运动，无法据此确认覆盖率。详见 review1-retry.json、mid1-retry.json。

27bc686b 增量构建 19 包通过，安装检查 396 项通过。构建器对 tests_require 和跳过字节码编译发出警告。一次混合源码路径的测试触发四个 FORBIDDEN_RUNTIME_PATH，改用 scripts/production/run.sh 隔离安装路径后同组 229 项通过。补扫单测含 15 项。各轮测试有重复，不能累加。

逐箱数据见 summary/per_box.csv 与 index.html。cycle_s 从生成该箱到回位完成，未回位留空。simulation_s 为整轮墙钟时间，逐箱重复显示。下界与独立距离都指工具与机械臂，不能解释为 ULD 门框净距。原版 trial12 的两处门框接触详见 collision-A.png 和 collision-B.png，仅为被拒候选的离线诊断。
