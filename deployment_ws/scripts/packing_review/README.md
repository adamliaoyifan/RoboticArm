# G10 两箱人工复核

每箱由人确认单箱到位。操作员查看本箱规划后再独立决定是否允许执行。目前只读入口把第二步停在人工复核，不能授权运动、操作真空或登记 LOADED。没有跨箱自动推进。两个预览不能代替连续实机验收。

`packing.sh` 在子进程内重新加载 Humble 和本仓库的 Python 包、ROS 包索引和动态库路径，避免其他工作区的同名包抢先导入。可用 `./deployment_ws/scripts/packing.sh preview 1 --help` 验证导入。预览命令里的变量需要在运行命令的终端赋值，收到空值时脚本会列出相关选项。

## 粗标候选只读复核

仅在启动清单含 `profile_sha256` 时启用。粗标未签发，不能用于执行。检测器须在 `/luggage/pickup_identity` 提供与实测吸取域同一时间戳、到箱 ID、代次的配置和地面摘要。缺失、冲突或更换配置时停止。地图仍使用独立的场景和模型校验。

1. 使用恢复后的在线地图时，运行 `./deployment_ws/scripts/packing.sh g10 1`。本模式要求上料后有新的传感器融合。完成只读复核后记下第一箱输出目录。
2. 仅在有独立第二箱及放后观测时，运行 `./deployment_ws/scripts/packing.sh g10 2 --previous-review "$FIRST_OUT"`。手动入口 `packing.sh preview 2` 同样需要该参数。静态推演不能证明放后更新。
3. 第二次核验要求同一发布者、地图代次、配置和地面摘要。地图和观测版本均须增加。按第一份已核验轨迹的预计落稳位姿，在箱顶中心及四个象限中心各取一个距顶面半格的内部体素。五格必须从空闲变成传感器实测占据。这只验证局部观测与预期相符，不能证明实物身份或装载完成。
4. 失败查看 `stopped.json` 的阶段和原因，以及当次请求目录中的原始快照。复核成功只生成 `REVIEWED_ONLY` 记录。回退时使用原始启动配置重新开始，禁止复用候选的地面或复核记录。

## 双机吸取规则

双机默认使用动态判据。使用 `acceptance.sh plan --orin-host 用户@主机 --orin-root 仓库绝对路径 --pickup-policy strict` 时，Orin 按本机设备文件解析严格判据，并在启动前核对规划端的生效摘要。手动分别启动时，`orin` 与 `plan` 都要指定 `--pickup-policy strict`。可加 `--dry-run` 查看命令。

## 从 G10 预扫描启动

在仓库根目录运行 `./deployment_ws/scripts/acceptance.sh g10 "$B"`，其中 B 指向已核验的原生预扫描目录。它会同时加载固定抓取区、原有 G10 吸盘配置和 [相机候选](../../config/g10_camera_preview.yaml)。已有 local 时不要重复启动。只传 `local --prescan` 会使用全图检测。先加 `--dry-run` 可检查参数而不启动节点。

本机 G10 快捷入口显式选择 `--pickup-policy g10 --g10-camera`，默认试用 scale_full。启动前核对固定观察位和相机。候选仅校正抓取测量。深度增益作用于光学深度，刚体修正在原光学位姿之后合成。不发布 TF，不改变原生 Livox 图或吸取门槛。运行目录的 launch.json 记录候选摘要。

地面在首次取得有效箱顶、同时间戳掩码、稳定深度和基座变换时初始化。空画面或看不到箱边地面时不签发参考。ULD 外轮廓只用于排除，外围取样区域可能进入 ULD 时拒绝。换箱只更新箱体与吸取域，继续检查外围地面一致性。出现 PICKUP_FLOOR_CONFLICT 或 PICKUP_FLOOR_RESTART_REQUIRED 时核对基座、工位、相机和上料台，结束旧会话后重新初始化。

恢复 G4 时退出原 G10 会话，同时重启检测、定向复核和 Prepare，再执行下面的命令。移除 --dry-run 前确认旧图已停止。相同区域与吸盘配置保留，原光学参数和逐帧支撑估计恢复。新启动清单没有相机候选 `profile_sha256`。需要回退旧版本时恢复对应的完整安装和原配置，按该版本文档启动 local，重新核对相机与 Livox 摘要。旧地面、吸取域、候选和规划缓存均不可复用。

```bash
./deployment_ws/scripts/acceptance.sh local --prescan "$B" --pickup-policy g4 --pickup-region deployment_ws/config/g10_pickup.yaml --dry-run
```

原生地图按 LiDAR 安装、展开模型、几何、观察器配置与自遮挡依赖校验。旧版地图没有独立的自遮挡回执，[历史配置](../../config/g10_legacy_masks.json)只记录经核对的归档清单摘要及对应自遮挡摘要。缺失或不匹配时从扫描重建。新图保存实际参数摘要。

## 已从预扫描启动时的快捷入口

直接编辑 [g10_preview.yaml](../../config/g10_preview.yaml)。每次启动读取一次，无需重启 local 和 Web。运行目录和检查点从在线节点获取，输出目录自动生成。

```bash
./deployment_ws/scripts/packing.sh g10 1 --check
./deployment_ws/scripts/packing.sh g10 1
```

首条命令核对配置、在线版本和栅格边界。实测覆盖在推演读取完整快照后检查。第二条命令显示配置、场景和标定摘要。与核准记录核对后输入 MATCH，再按提示确认上料和复核。可用 `--config /路径/自定义.yaml` 指定另一份完整配置。未使用粗标候选时，第二箱用 `g10 2`，箱号只作标记。

默认检查区域取自 R1948，按 x0 y0 z0 x1 y1 z1 排列，上界不含。该区域用于检查覆盖，联合规划自行选点。换工况后重新核对区域。默认年龄上限 10 秒参考了本机完整快照约 6 秒的读取时间，也会影响关节与检测时效检查。所有数值仅作静态推演参考，现场使用前请核对。快捷入口不授权执行。

## G10 固定观察位的单箱抓取区

在启动 local 时加 `--pickup-region deployment_ws/config/g10_pickup.yaml`。区域只选箱，原路径和等内容副本的行为相同。这份配置只适用于当前 D555 的 640 × 360 画面和固定观察位。左上角为像素原点。相机、分辨率、观察位或上料位置变化后，重新核对完整箱框和边界。修改抓取区需要重启 local。未指定该参数时保留全图检测。

```bash
./deployment_ws/scripts/acceptance.sh local --prescan "$B" --pickup-region deployment_ws/config/g10_pickup.yaml
```

只使用完全位于区域内的唯一实测货物框，标签、实例和检测框使用同一实例。不沿用历史框。零框、多框或实例缺失时不输出抓取目标。范围只作用于抓取侧 RGB-D，ULD 检查区仍由 g10_preview.yaml 控制。检测服务的原始回复及摘要保存在本次复核目录的 detection.cdr 和 detection.json，静态推演位于 static-study 子目录。若提示 DETECT_NO_SEALABLE_PATCH，当前吸附模型没有找到通过检查的候选位置，应停止并核对箱面与深度质量。

## 现场预扫描与恢复

在 Orin 仓库根目录运行。每个终端使用相同的目录变量。换场景或重新采集时换新目录。下面的三个目录应事先不存在。

```bash
S=./deployment_ws/scripts
B="$HOME/robotarm_bags/g10-prescan-01"
RUN="$HOME/robotarm_bags/g10-preview-01"
```

1. 终端一运行 `$S/acceptance.sh local --run-dir "$HOME/robotarm_bags/g10-scan-01"`。终端二运行 `$S/acceptance.sh check`。等待传感器、关节、规划和地图检查通过，现场确认 ULD 布置、场景与标定，核验预扫描覆盖。需要查看实时图时另开终端运行 `$S/web_lite.sh`。
2. 终端二运行 `$S/packing.sh save "$B"`。默认要求保存前在线快照在 2000 ms 内，可用 `--max-age-ms` 指定。保存的是原生概率树、传感器历史、场景与地图配置。静态高程从同一个检查点离线还原。保存不会重置在线地图。检查输出时间和版本，只有包含完整 SHA256SUMS 的目录能恢复。若失败保留目录排查，重试用新目录。
3. **验证冷启动**时运行 `$S/acceptance.sh stop local`，等 `$S/acceptance.sh status` 确认已退出。保持现场不变，在终端一运行以下命令。若只验证同一在线地图的预览，可跳过重启，改用原来的扫描运行目录作为 RUN。

```bash
$S/acceptance.sh local --prescan "$B" --run-dir "$RUN"
```

4. 终端二重新运行 `$S/acceptance.sh check`，确认预扫描摘要、VALID 和最新融合版本。恢复在首次订阅前完成，新 epoch 在收到新融合后才可用。保留原始采集时间与未知区域。若现场有变化，重新扫描。恢复不会继承以前的交接或审批。
5. 单独启动 `$S/web_lite.sh --prescan "$B"`，已有查看器时先退出。打开 <http://127.0.0.1:8789>，切换静态预扫描、OCC 融合与单帧雷达。静态层仅显示最高占据表面，实时关节与点云可以叠加。网页只负责显示。规划读取在线完整体素和同版本表面。历史 R5576 也可给查看器作对照。
6. 在下方单箱命令中指定同一个 B。保存后未重启时校验原发布者和 epoch，冷启动时校验恢复摘要、模型、场景、更新后的观测版本及时间。LOAD 后须有新的融合。覆盖不足或来源变化时停止。第二箱使用同一在线地图，另选 OUT 并改为 `preview 2`。不要在两箱之间重载第一箱之前的旧图。

### 只读静态预览遇到版本变化

默认连续融合。若采集或规划时出现 `OBSERVER_SOURCE_CHANGED_DURING_CAPTURE`、`HANDOFF_MAP_CHANGED`，说明在线地图已变化。先检查现场变化、采集时间与日志。在现场静止、只做规划复核时，可以在上述冷启动命令加 `--prescan-interval-ms 15000` 试验每 15 秒接纳一帧。其余帧跳过，点云显示仍可实时更新。此例仅用于复现隔离测试，不能保证覆盖完整的准备时间。仅本机 local 新建预扫描地图支持该选项。退出再按默认方式启动即可恢复连续融合。

采样期间地图会过期，check 和 LOAD 可多等一个采样周期。地图年龄仍按实际采集时间检查。现场核准的时效预算不足时停止，不要通过放宽核验来消除报错。周期采样不适用于动态场地或运动执行。当前未接入放后更新与自动返回。

## 查看存档

在 Orin 仓库根目录运行。输出为独立 HTML，不启动服务器，浏览器不会自动打开。文件已存在时拒绝覆盖。

```bash
P=./deployment_ws/scripts/packing.sh
$P map docs/status/evidence/g10-occ-20261215-1630 /tmp/G10-R5576.html
$P preview 1 --help
```

历史地图只作对照。在线预览从当前 Observer 读取同一份快照的高程和三维证据。页面显示最高占据体素和参考模型，不显示完整碰撞体积、负载或实时机器人状态。

## 抓取位看不到舱内时的静态推演

当 Livox 在抓取位看不到 ULD 时，INTEGRATED 可能有接收点却没有舱内空闲或命中栅格。此时实时 check 仍会失败。只读推演可在下面的单箱命令中把 `--prescan "$B"` 换成 `--static-prescan "$B"`。使用同一在线地图或从对应检查点恢复的地图，要求当前版本与基准完全一致。若已移动箱子、改变场景或无法确认，取消并重新预扫描。检查点的保存时间和最后收到点云的时间都不能证明舱内最后被看到的时间。

操作员要先确认现场与存档一致再输入本次 LOAD-STATIC 码。仍要求新的传感器回执、有效地图、目标区实测覆盖、关节和新的单箱检测。无舱内命中的回执仅作传感器活动记录。推演结果写入 `static-study/` 和 `review.html`，标记 STATIC_STUDY_ONLY，不生成实时交接，不证明放置后环境。若第一箱已经放置，第二箱需要重新核验包含第一箱的新地图。不要把同一静态基准的两个推演算作两箱放置。

## 在线单箱预览

使用验收的只读 local 图。现场按独立核准的参数提供以下环境变量。RUN 是该次启动含 launch.json 的目录，OUT 是新目录。SCENE_SHA 与 ROBOT_XML_SHA 来自核准的场景文件及展开的机器人描述。XYZ 是原生栅格半开检查范围。静止窗口、容差、最大观测年龄和准备时间预算由现场确定。缺少这些输入时不启动。不要将历史 R5576 作为实机地图来源。

```bash
./deployment_ws/scripts/packing.sh preview 1 --prescan "$B" \
  --run-dir "$RUN" --out "$OUT" --operator-id "$OPERATOR" \
  --scene-sha256 "$SCENE_SHA" --calibration-sha256 "$ROBOT_XML_SHA" \
  --target "$X0" "$Y0" "$Z0" "$X1" "$Y1" "$Z1" \
  --stationary-window-ms "$WINDOW_MS" --stationary-tolerance-rad "$TOLERANCE" \
  --max-age-ms "$MAX_AGE" --prepare-budget-s "$BUDGET"
```

1. 启动时记录当前实测观察位到 anchor.json。确认本次只上了一箱、退出手动控制、工具空载且静止后，按终端提示在五分钟内输入本次 LOAD 码。其他输入取消。上料后须有新融合回执和新检测。
2. 服务复核成功才生成 review.html。按采样点拖动滑块，检查抓取、搬运、撤离、箱体系吸盘偏移和世界系落点。滑块按点编号前进，时间显示在各段内部，不能据此评估执行速度。
3. 复核通过时，在十分钟内将末帧显示的 REVIEW 码输入启动终端。只有“已阅”会写入 reviewed.json。取消、超时或异常查看 stopped.json 和 events.jsonl。离线复核不能证明地图或计划仍有效。
4. 另有核验过的 H2 stack 交接目录时，可用 `packing.sh review 交接目录 新文件.html` 离线查看。没有现场会话的页面不提供复核码。

真实两箱执行仍须接入独立授权与实时复核、控制器和真空反馈、放后地图确认、返回首箱观察位与 HardwareCycle 记账。第二箱必须在第一箱完成并允许新到箱之后单独确认，不能继承第一箱授权。

## 核对每次上料的身份

`g10` 和 `preview` 都在操作员输入本次 LOAD 或 LOAD-STATIC 码、通过关节复查后，才向 `/luggage/current_box` 发布一次身份。无需另外启动发号节点。`--check` 和 MATCH 都不会分配身份。消息为可靠、瞬态本地、深度 1 的 String，JSON 只含 schema 2、随机的 manual-UUID 和非零 uint32 generation。箱号 1 或 2 可重复使用，每次确认都会获得新身份。尺寸、姿态和吸附区域仍由感知测量。

在本次复核目录的 `events.jsonl` 查看 instance_id 和 generation。`arrival.json` 记录检测调用前收到的身份回报和时间，静态推演写入 `static-study/`。实际规划输入以同帧的 `detection.cdr` 和 `domain.cdr` 为准。检测标签可以仍为 detected_box。生成复核页、失败或 Ctrl+C 时，独占发布者会发布空身份，感知等待下一次确认。强制杀进程无法保证清空。

| 停止原因 | 核对项 |
| --- | --- |
| CURRENT_BOX_PUBLISHER_CONFLICT | 检查是否同时运行了其他复核或仿真发箱节点。 |
| FRESH_MANUAL_PICKUP_DOMAIN_REQUIRED | 检查抓取侧感知是否收到本次身份，并在 `/luggage/suction_top_domain_v2` 回报相同身份和新时间戳。 |
| MANUAL_PICKUP_IDENTITY_MISMATCH 或 MANUAL_PREPARE_IDENTITY_MISMATCH | 对照本次回报、检测时间和规划输入。不要复用旧帧。 |
| DETECT_NO_SEALABLE_PATCH | 即使身份有效，箱面也可能没有合格吸点。查看下方回放。 |

## 离线复查粉色箱

在仓库根目录运行。脚本只读取已保存的五帧和本机安装的感知包，不启动 ROS 节点。它会重新生成同名分析结果。更换安装版本后请先保留原结果，并核对 summary.json 中的输入和算法摘要。

```bash
(
  repo="$PWD"
  here="$repo/deployment_ws/scripts"
  source "$here/packing_review/environment.bash"
  OPENBLAS_NUM_THREADS=1 python3 -B "$here/packing_review/surface_report.py"
)
python3 docs/status/evidence/orin-g10-arrival/contact.py
```

[五帧图](../../../docs/status/evidence/orin-g10-surface/surface.png) 每行从左到右显示世界坐标高度、相对顶面平面的平滑残差、窗口中心及首个拒绝原因。横纵轴为各帧局部网格，每格 5 mm。白色空洞表示缺少数据。中图和窗口内单独拟合的局部平面基准不同。[逐窗口数据](../../../docs/status/evidence/orin-g10-surface/windows.csv) 中长度单位为米，空白表示该原因没有返回对应指标。[分析记录](../../../docs/status/evidence/orin-g10-arrival/README.md) 说明阈值和测量限制。

## 只记录峰谷差

`acceptance.sh local --prescan "$B"` 默认使用原动态判据。显式指定 `--pickup-policy g10` 启用实测整面，`--pickup-policy g4` 仅使用峰谷差设置。两者均可用 `--preview-suction-file` 指定副本，默认加载 [g10_suction.yaml](../../config/g10_suction.yaml)。默认 `max_peak_to_valley_mm: null`，常规候选和定向复核都保留峰谷差测量，有限峰谷差不参与淘汰。需要恢复筛选时填正数，例如 `max_peak_to_valley_mm: 6.0`。local 的 `--pickup-peak 6mm` 或 `--pickup-peak record` 优先于该文件，仅允许显式 G4/G10 使用。更改后重新启动 local。启动输出会显示“G10 峰谷差 只记录”或阈值。其他启动组合沿用原模型。

`/luggage_detector/stream_stats_json` 的 `timing_ms` 在只记录时包含 `peak_to_valley_count`、`peak_to_valley_min_mm`、`peak_to_valley_median_mm`、`peak_to_valley_max_mm`，统计已计算出有限峰谷差的窗口。第一阶段就被拒绝的窗口没有局部平面残差。候选消息和 CSV 的 `peak_to_valley` 单位仍为米。

前一节的回放命令加 `--preview` 可按当前 G10 配置生成[对照图](../../../docs/status/evidence/orin-g10-pv/surface.png)及[逐窗口记录](../../../docs/status/evidence/orin-g10-pv/windows.csv)。预览报告保留已接受的候选及拒绝诊断，首因列中的 ACCEPTED 标注通过的候选。默认回放保留动态模式全部拒绝的五帧对照。

## 离线复验整块海绵

在已加载 Humble 和本工作树安装的终端运行。只展开参数，B 指向已留存的扫描目录。每次切换都要成组重启检测和 Prepare，旧观测、定向复核与证书均不能沿用。

```bash
deployment_ws/scripts/acceptance.sh local --prescan "$B" --dry-run
deployment_ws/scripts/acceptance.sh g10 "$B" --dry-run
deployment_ws/scripts/acceptance.sh local --prescan "$B" --pickup-policy g4 --dry-run
```

| 入口 | 接触策略 | 峰谷差 | 候选相机 |
| --- | --- | --- | --- |
| local | dynamic | 6 mm | 关闭 |
| g10 | g10，实测整面 | 只记录 | 开启 |
| local 加 g4 | g4，旧搜索 | 只记录 | 关闭 |

在检测和 Prepare 的 `pickup_profile` 日志比对 `contact_model_hash`。设备原文件摘要是 `source_sha256`。相机摘要单独核对。G10 继续要求 180 mm 整面及四周各 15 mm 的实测支持。面内高度阶差仍受 4 mm 限制。

设置 `G10_FIVE` 为原始 NPZ 目录，`G10_PIN` 为 G5 的 run1/manifest.json，`PLAN` 为含 pick_pose_limits.json 的计划目录，`G10_OUT` 为证据目录。评分四边形只与已锁定的五个时间戳关联。以下命令不会发出运动或真空请求。

```bash
export ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export PYTHONPATH="$PWD:$PWD/src/luggage_perception/test:$PWD/src/luggage_planning/test:$PWD/src/luggage_gazebo:$PWD/deployment_ws/scripts:$PYTHONPATH"
for stage in baseline geometry quality integration; do
  python3 -m luggage_perception.eval.pickup_replay --stage "$stage" --out "$(mktemp -d "$G10_OUT/$stage.XXXXXX")" || break
done
```

baseline 复现旧策略零候选。geometry 独立检查两种网格对齐方式和六种角度。quality 复核第一名、同戳定向查询和合成对照。逐窗表的 metrics 列在交叉对照中指向相应 NPZ 的行号，按时间戳和几何策略查找文件。integration 需要同级 G4 地图存档、原始检测及 R1948 存档，用两箱替身和启动展开验证回退。原生 Prepare 与 Check 另见规划包的 test_pickup_prepare_bridge.py。

性能阶段要求本工作树和 g10-g5/d05 的独立工作树各有匹配安装。对比五对原始耗时、30 秒地面复用和两套全量评分，保留失败输出。脊面 p95 只计吸取更新。五帧吞吐从测量入队到结果可读。

```bash
python3 -m luggage_perception.eval.pickup_replay --stage performance \
  --parent "$(git merge-base HEAD g10-g5/d05)" --out "$(mktemp -d "$G10_OUT/performance.XXXXXX")"
```
