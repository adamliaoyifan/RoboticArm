# Request-scoped pickup evidence

## 在 Orin 上保存每次拾取的输入和结果

在 `deployment_ws` 下启动事件驱动、同进程拾取。此命令启动现场传感器。

```bash
./scripts/orin_perception.sh pickup_mode:=event pickup_in_process:=true
```

Orin 的这个组合默认启用 `pickup_evidence_dir:=auto`。每次启动新建
`~/robotarm_bags/picks/<日期时间>_<随机后缀>/`。用 `pickup_evidence_dir:=disabled`
关闭，或传入一个独占目录。普通连续模式保持原样。无需启动 rosbag 或打开图像镜像。
原始传感器、TF 和关节的长时间录制仍由常规录制入口负责。

检测节点的 `pickup_observation` 日志给出 `request_id` 和 `observation_id`。
服务调用自动生成请求 ID，动作重试复用同一请求时只写一份。目录下每个
`<请求 ID 的 SHA-256>/manifest.json` 对应一次请求。以 `success=true` 且
`status=saved` 判断成功记录完整，并用下方命令校验内容。

| 通道 | 本地数据 |
|---|---|
| `rgb`、`depth`、`rgb_info`、`depth_info` | 选中采集的预处理图像和两份内参，按各自采集戳匹配 |
| `mask`、`instance_mask`、`cloud`、`detections` | 语义及实例掩码、货物点云、YOLO 检测框 |
| `pick` | 服务或动作返回的完整 `DetectedLuggage`。JSON 中也列出箱顶位姿和各吸附候选的编号、排名及接触位姿 |
| `top_domain` | 检测器已生成有效顶面支持区域时，额外保存对应的 `SuctionTopDomainV2` |

位姿沿用 `pick.frame_id`，位置单位为米，四元数按 x、y、z、w 表示。候选排名由感知给出。
规划器最终执行的目标需另查规划和执行记录。重新运行模型还需匹配的配置、权重、TF 和关节数据。
失败请求保留前后窗口的传感器上下文，窗口不继承先前请求的位姿。每个目录的文件和请求数有上限，见下文。

## Collector contract

Use one local directory per run and one writer per directory. A detector that
enables `pickup_evidence_dir` creates a `PickupEvidence` owner for that path.
An empty directory parameter also disables recording. In the composed
pipeline each producer supplies its immutable message before mailbox delivery.
The collector creates no image subscriptions and never supplies an online observation.

Call `begin(request_id, **metadata)` once at admission. Feed immutable ROS
messages to `note(topic, msg)`. The default required channels are `rgb`,
`depth`, `rgb_info`, `depth_info`, `mask`, `instance_mask`, `cloud` and
`detections`. Select the required channels for the active sensor profile at
construction. Other channels such as TF and joints are retained in failure
windows when provided. Pass JSON metadata only, including instance, generation
and epoch. A rejected duplicate or over-limit request returns false.

On a terminal result call `end(request_id, success=..., reason=...,
observation_id=..., rgb_stamp_ns=..., depth_stamp_ns=..., selected=...)`.
The selected mapping supplies the actual consumed ROS messages. Otherwise
the owner requires one exact match per required channel since admission.
RGB and RGB calibration use the RGB stamp. Other camera outputs use the
aligned depth stamp. Optional `suction_capture` pins the detector's existing
staged evaluator input by instance, generation and depth stamp. Failures
preserve arrivals within two seconds before and after the terminal event
on the local monotonic clock. Missing channels, incomplete windows and
write errors appear in the manifest or the owner's `errors` dictionary.
The in-process launcher also retains `input_rgb` and `input_depth` before
decoding and pairing when recording is enabled. These failure-only channels
can isolate a missing sensor even if the preprocessor emits no pair.
Older acquisitions and late arrivals remain available for context and are
marked `not_received_during_request` if no fresh sample reached that stage.

The worker writes serialized CDRs and publishes each manifest last. Call
`flush(timeout=5.0)` outside callbacks to wait for pending writes. Check the
return value and `errors`. `close()` returns immediately and marks any truncated
failure window incomplete. Flush before process exit. The default budgets are
256 MiB of retained ROS messages, 4 GiB of CDR files and 256 request IDs per
root. The oldest unpinned message goes first under memory pressure. Disk
pressure records a missing item and keeps existing cases. These budgets do
not change frozen observation retention.

After sourcing the workspace, look up an exact request on the capture host.

```bash
/usr/bin/python3 -m luggage_perception.pickup_evidence_store ROOT REQUEST_ID --observation-id OBSERVATION_ID
```

The optional observation ID must match. The reader verifies each CDR digest
and returns its directory and replay metadata. `revoke(root, request_id)`
prevents later lookup. An optional `expires_at_ns` metadata field takes Unix
nanoseconds. Unavailable, expired and revoked IDs never select another case.

## G10 整面海绵预览

显式选择 `pickup_policy:=g10` 和 `preview_suction_file:=$PWD/deployment_ws/config/g10_suction.yaml` 时，
`measured_foam: true` 启用实测整面检查。设为 `false` 或省略此项恢复原算法。
相机候选和抓取区域均不选择吸取规则。峰谷差是否只记录由 `max_peak_to_valley_mm` 独立决定。
文件哈希只标识来源。候选、吸取域、定向复核和 Prepare 使用同一生效接触摘要。

按相机光轴筛出的深度分量只负责初始拟合。实测模式会在原实例内检查被截去的
像素，要求它们有原始深度、属于获胜连通区且没有其他平面标签。候选搜索与
定向查询共享恢复后的支持域、原始高度和质量函数。5 mm 栅格逐格搜索，先检查
整个 180 mm 方形和四边各 15 mm 余量，再按距离箱体中心由近至远检查质量。
4 mm 台阶上限用于 5 和 10 mm 间距的原始高度差。沿边缘跟踪连续同向跳变，
原始格要求 8 个连续样本，2 × 2 实测邻域要求 6 个。短小缺陷仍需现场验证。

查看 `suction_supported_centers`、`suction_candidates_evaluated` 与
`suction_scan_capped` 可区分缺少完整支撑、质量拒绝与搜索预算用尽。
预览结果不签发执行许可。缺失同戳身份、地面或地图时应继续保留各阶段拒因。
