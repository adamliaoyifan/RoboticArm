# 相邻帧配准耗时抽测

本页是讨论附件。[本轮计划](TASK.md)只要求测量、飞点过滤和固定配置的地图核验。下方命令和后续对照均不在执行清单中。

只读 jerk5 原包。对已有侧壁基线中两帧均通过默认 FK、同速档、间隔 <130 ms 的相邻扫描，按时间等距取每档 20 对。registration_pairs.json 固定前一帧索引。允许复用帧。以 FK 转到基座后的全帧为输入，前帧作为缓存目标。只测配准开销，不评分真值精度。复跑命令见下节。

| 边界 | T1 | 触发 | T2/T3 | 窗口 | 格式与预算 | 检查 |
|---|---|---|---|---|---|---|
| MCAP 到 FK | 原始序号、header、点数、分片、时延 | 哈希、时间、解码或 FK 异常 | 原始包哈希、索引和关节区间 | 两帧和每端 110 ms 关节上下文，与既有评测器一致 | JSON 和外部只读 MCAP 引用 | 对照 pairs 复跑 |
| 体素、匹配、求解、ICP | 同一对索引、各阶段点数或匹配数、时间、位姿、内点率 | 异常、非有限值、空匹配或超过 100 ms | 同一对点云由原包重放，保留阶段记录和配置 | 两帧足以重建，无跨对状态 | JSONL、JSON 共 ≤2 MiB/次 | 查看 trace 和 summary |

只保留本次完整抽测，累计 ≤4 MiB，文本无需压缩。临时编译目录单独移除。计时区内只用单调钟和内存记录，预计追踪开销 <1 ms/对，文件写入在区外。所有 60 对可回放、哈希及输出完整且无非有限值才可报告。无 ROS 订阅，无额外 QoS、掉包或排队。若中途失败，按最后一行之后的索引定位，结果不可用于验收。

增加稀疏组交叉检查。只改变粗体素和对应的法向、FPFH 搜索半径。两组各留一份完整结果。以相对 FK 多转 1° 作为肉眼排查的大修正标记，不作为误差真值或产品门限。保存全部位姿。初次构建使用旧 pybind11 时绑定崩溃，未纳入统计。以下命令固定 2.13.6。

## 复跑

从工作区根目录执行。使用分支内的评测器，沿用 FK 评测环境，另需 Open3D、SciPy、CMake、Eigen、pybind11、OpenMP 和网络。下列操作仅在临时目录编译开源依赖，使用系统 Python。原始包另供。Linux x86 使用 Open3D 0.19.0、SciPy 1.15.3、NumPy 2.2.6。在 Orin 上需准备对应架构的 Open3D。

```bash
source scripts/setup/env.sh
set -eo pipefail
T=$(mktemp -d)
P=plans/mid360-lidar
D=docs/status/evidence/mid360-lidar/$(date +%Y%m%dT%H%M%S)/registration
bag="$HOME/work/robotarm_bags/teleop_jerk/teleop_jerk5/teleop_jerk5_0.mcap"
/usr/bin/python3 -m pip install --no-deps --target "$T/deps" pybind11==2.13.6
while read -r folder repo rev; do
  mkdir "$T/$folder"
  curl -fsSL --retry 2 "https://codeload.github.com/$repo/tar.gz/$rev" |
    tar xz --strip-components=1 -C "$T/$folder"
done <<'REVS'
te MIT-SPARK/TEASER-plusplus 52a9c52ee7d4c838c5e8a75458c33178be5bfb70
pmc jingnanshi/pmc a2dfd612a501bca83c47206255dbbff619481f97
tinyply ddiakopoulos/tinyply c9bb690dfe5e9105961e9e28120c48c9ae084bc6
spectra jingnanshi/spectra 5c4fb1de050847988faaaaa50f60e7d3d5f16143
REVS
cmake -S "$T/te" -B "$T/build" -DBUILD_PYTHON_BINDINGS=ON -DBUILD_DOC=OFF \
  -DENABLE_DIAGNOSTIC_PRINT=OFF -DBUILD_TESTING=OFF -DFETCHCONTENT_SOURCE_DIR_PMC="$T/pmc" \
  -DFETCHCONTENT_SOURCE_DIR_TINYPLY="$T/tinyply" -DFETCHCONTENT_SOURCE_DIR_SPECTRA="$T/spectra" \
  -DPYTHON_EXECUTABLE=/usr/bin/python3 -DCMAKE_BUILD_TYPE=Release \
  -Dpybind11_DIR="$T/deps/pybind11/share/cmake/pybind11"
cmake --build "$T/build" --target teaserpp_python -j4
export PYTHONPATH="$T/build/python/teaserpp_python:$PYTHONPATH"
export OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
for size in 0.15 0.05; do
  COARSE_M="$size" /usr/bin/python3 -X faulthandler "$P/registration_timing.py" "$bag" "$T/fk" "$D/$size"
done
```

计时按单帧新增计算求和。每对当前帧和前帧均先转到 elfin_base_link，整帧去畸变后拼片，每帧只估计一个刚体修正。前帧的体素、法向、FPFH 与特征搜索树按缓存计，当前帧的这些开销均计入。各 ICP 调用包含其内部目标点树构造。固定预热一次，依次执行三条路径，公用步骤只计算一次再分别计入。计时不含磁盘、解码、FK、队列、发布、OCC 或图优化。TEASER++ 使用刚体模式，PMC_EXACT、5 cm 噪声界，双向最近邻中取特征距离最小的至多 300 对。精配准均为 2 cm 体素、4 cm 对应距离、最多 10 次点到平面 ICP。双级 ICP 额外做 8 cm 对应距离、最多 6 次的粗配准。体素大小仅用于估计修正量。

## 工作站抽测结果

Ryzen 9 9950X3D，OpenMP 4 线程。每档 20 对，相邻对有共享帧。原始点数中位数 19,968，FK 后约 16,750。两轮各 60 对均产生有效数值。单个历史包中可由默认 FK 处理的子集，未含 IMU 辅助插值。不能据此推算整包接受率、Orin 实时性或绝对精度。

| 配准路径 | 粗体素 | P50 / P95 / 最大 ms | 超过 100 ms | 相对 FK 旋转超过 1° |
|---|---|---|---|---|
| FK 初值 + 点到平面 ICP | 无，引用 5 cm 组中的直接路径 | 20.98 / 25.41 / 28.16 | 0/60 | 0/60 |
| FK 初值 + 两级 ICP | 5 cm | 31.99 / 37.85 / 39.77 | 0/60 | 0/60 |
| FK 初值 + 两级 ICP | 15 cm | 21.90 / 29.64 / 31.80 | 0/60 | 0/60 |
| FPFH + TEASER++ + ICP | 5 cm | 229.79 / 262.09 / 266.77 | 45/60 | 29/60 |
| FPFH + TEASER++ + ICP | 15 cm | 63.04 / 71.11 / 79.03 | 0/60 | 3/60 |

5 cm 时双向最近邻匹配 P50 为 159.24 ms，TEASER++ 求解为 1.09 ms。15 cm 时分别为 20.32、1.33 ms。限制求解到 300 对匹配不会减少之前的全量特征搜索。结果仅代表这套 Open3D、SciPy cKDTree 和 TEASER++ 配置。源码参考 [MIT-SPARK 示例](https://github.com/MIT-SPARK/TEASER-plusplus/tree/master/examples/teaser_python_fpfh_icp)。

重点复查 5 cm 的第 229→230 对，旋转 50.81°，精配准重叠指标 fitness 仅 0.021。15 cm 快速组第 417→418 对仍旋转 6.64°，fitness 0.283。直接 ICP 静止组也有约 0.20° 的旋转修正中位数。各路径独立估计当前帧到前帧的残差变换，无 FK 软约束或拒绝门限。没有外部位姿真值。大修正只是待查异常，小修正也可能增加抖动。

[5 cm 计时](baseline/registration/5cm.json) · [15 cm 计时](baseline/registration/15cm.json) · [历史运行环境与输入哈希](baseline/registration/provenance.json)。两组使用[相同的帧对索引](registration_pairs.json)。复跑产生的 `trace.jsonl` 和 `manifest.json` 留在各自的本地输出目录，按 `dst.index` 可定位具体帧对。

## 后续研究设想，暂不执行

- 保留 FK 原样作为基线，在固定舱壁、地板和角点上试验带 FK 先验的点到局部子图配准。剔除机械臂、载荷和有变化的箱体。约束不足时仅更新可观方向，低重叠、超时或异常修正回退到原有合格 FK。留出独立夹具以验证固定面偏差、重复扫描、静止抖动和错误清空率。配准用降采样点，OCC 保留原分辨率，射线原点和终点同时修正。
- 只对同一场景状态下的重复预扫描试验关键帧图。使用 FK 位姿先验、相邻约束与经过验证的重访约束。和局部配准比较，计入图求解和重建 OCC 的总延迟。修正后的历史需按新位姿回放射线。参考 [Open3D 多视图配准](https://www.open3d.org/docs/latest/tutorial/pipelines/multiway_registration.html)。
- Orin 上按实际节拍回放，全帧估一次修正并关联各个时间片。分别记录雷达独占和实际并发负载下配准 P95/P99、处理积压、原始扫描数、分片数、INTEGRATED 回执数与快照年龄。10 Hz 的周期为 100 ms，启动文件中的 2 s 是预览预算。尚未验证 Orin 或子图、图优化性能。
