# P3 纯 LiDAR 复核

在归档机上从空图回放同一批 708 帧，对比 Recorded 10 mm、Recorded 20 mm 和 BoundedSurface 10 mm。只读本地归档，不启动节点、不写回部署参数。结果用于定位问题，不能签发放置许可。

## 输入和命令

在未加载其他工作区的终端，从仓库根目录构建当前分支的观察器。使用 Ubuntu 22.04、ROS 2 Humble、系统 Python 3.10、g++、OctoMap、OpenSSL、yaml-cpp、NumPy 和 SciPy。回放还依赖 ROS Humble MCAP 插件、rosbag2_py、Matplotlib 和 Noto Sans CJK。与 R1948 纯几何回放相比，这里还需要原始录包、固定输入和上次清空事件索引。Git 只带脚本和 SHA256 清单。

- [现场归档清单](archive.sha256)相对第一个参数。需要 G6 逐帧 TF、端点与掩码，纯雷达格高、射线与原判定，以及 D47 固定位置。
- [录包清单](bags.sha256)相对第二个参数。包含 12 月 15 日 MCAP、元数据及观察器原始 YAML。只在回放进程内覆盖分辨率和策略。
- 第三个参数是尚未存在的目录。输出保留完整网格、帧级统计、图表和日志。在空闲机器运行，避免和实机采集争用 CPU。

```bash
source scripts/setup/env.sh
export CMAKE_BUILD_PARALLEL_LEVEL=5
colcon build --base-paths src --packages-up-to uld_occ_observer \
  --parallel-workers 2 --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
source install/local_setup.bash
archive="$HOME/RoboticArm-master/docs/status/evidence"
out="$archive/g7-prescan/u0-$(date +%Y%m%d-%H%M%S)"
bash scripts/g10_planes/lidar/run.sh "$archive" "$HOME/robotarm_bags" "$out"
(cd "$out" && sha256sum -c SHA256SUMS)
```

## 读取输出

| 文件 | 用途 |
|---|---|
| run.log、exit | 代码版本、工作树状态、输入摘要、退出状态。非零时查看各阶段的 log |
| grid.csv | 固定 834 个位置的保留、清空、未知和原生去重结果。20 mm 的投影格数不能充当独立样本数 |
| branches.csv、rays.csv | 264 格清空的原帧和 BoundedSurface 自身最后清空帧。last 字段为空表示从未清空。多个射线共用一次更新 |
| conflicts.csv、overlay.png | 123 格冲突的空间位置和双峰筛选。边缘按估计掩码划分 |
| reference-lines.csv、line-check.csv | 760 mm 参考面交点配对及实测端点敏感性。主口径为 1 mm 内每列至少 3 对。无合格列时不判定标定阈值 |
| timing-summary.csv | 所有 708 帧的 collect 加 apply。native 为不带探针的 BoundedSurface。四个进程并行，时延只作本机复查 |
| verify.log | 地图、掩码、端点和关键数量的确定性复核 |

[回放入口](replay.cpp)按传感器原点到端点的三维距离筛选。斜距小于 0.6 m 的点不参与任何射线更新。Recorded 10 mm 须与历史原图逐字节相同。仅诊断程序通过 GCC 的 `-fno-access-control` 读取扫描内部统计，并在最后展开离线副本的树，与逐帧变更核对。原生程序和库均使用正常访问控制。两个 BoundedSurface 进程的最终网格必须相同。不要把探针编译选项用于生产构建。

[现场夹具采集](fixture/README.md)独立执行。仅运行本目录的回放不会采集新数据。

原生地图恢复与直立候选对照见 [R1948 回放](../README.md)。
