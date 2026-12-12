# 安装并核验 Newton 自由落体

在 Linux x86-64 主机另开一个没有加载 ROS、Conda 或其他研究项目的终端。
使用 CPython 3.12、uv 和支持 CUDA 的 NVIDIA 驱动。采样需要 `nvidia-smi`。
N1 只运行合成立方体，不需要相机、机器人、Isaac Lab 或 MuJoCo。
[依赖与来源](SOURCES.md) 列出版本、许可和排除的历史实现。

## 安装

从仓库根目录执行。临时目录只容纳研究环境和构建副本。保留工作区中的 `research/COLCON_IGNORE`。

```bash
unset PYTHONPATH PYTHONHOME
R="$PWD/research/packing_newton"
D="$(mktemp -d)"
V="$D/env"
uv venv --python 3.12 "$V"
uv pip sync --python "$V/bin/python" "$R/requirements.lock"
mkdir "$D/src"
cp -R "$R/runtime" "$R/policy" "$R/physics" "$R/sensors" "$R/episodes" "$R/evaluation" \
  "$R/arm" "$R/devices" "$R/cell" "$R/pyproject.toml" "$D/src/"
uv pip install --python "$V/bin/python" --no-build-isolation --no-deps "$D/src"
uv pip check --python "$V/bin/python"
cd "$D"
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 "$V/bin/python" -I -m pytest -q \
  -p no:cacheprovider --disable-warnings --tb=short src/runtime/tests/test_packing_n1.py
"$V/bin/packing-newton" probe
```

成功时 `probe` 输出解释器路径、版本、GPU 名称和 CUDA 驱动接口版本。
依赖缺失返回 `missing_package`，版本不符返回 `version_mismatch`，设备不可用返回
`cuda_unavailable`。三个错误都退出 1。用 `CUDA_VISIBLE_DEVICES` 选物理卡。
固定清单使用可见设备中的 `cuda:0`。以下命令可验证隐藏所有卡后的诊断。

```bash
CUDA_VISIBLE_DEVICES=-1 "$V/bin/packing-newton" probe
```

## 运行

将 `E` 设为主工作区 `docs/status/evidence/newton_policy/N1/<完整提交>/<新运行号>` 下的绝对路径。
每次运行使用新的输出目录。入口拒绝覆盖已有目录，也拒绝与随包清单字节不同的输入。

```bash
INPUT="$R/runtime/n1.json"
"$V/bin/packing-newton" verify N1 --manifest "$INPUT" --out "$E/live"
"$V/bin/python" -I -m packing_newton.measure --manifest "$INPUT" --out "$E/timing"
```

`live/result.json` 记录每次运行的设备、首步 CUDA 核事件、耗时和各世界结果。
每个世界只有水平地面和一个无约束的 10 cm 立方体，采用锁定 Newton 版本的默认材料。
初始底面离地 0.5 m，中心高 0.55 m，速度为零。每步 1/240 s，共 240 步。
每个世界的末态最低点离地误差须 ≤ 5 mm，质心速率须 ≤ 0.02 m/s。
单世界和八世界各跑一次。第三次只把世界 0 的初始 X 增加 0.25 m。
其余世界各步质心偏差须 ≤ 0.1 mm。

每个 NPZ 保存整个一秒释放窗口。第 0 帧是初态。数组 `pose` 为 [帧, 世界, xyz + xyzw]，
`velocity` 依次为线速度与角速度。按 `contact_count` 的逐步累计值切分
`shape0`、`shape1`、`point0`、`point1` 和 `normal`。使用保存的 `input.json` 作为
`--manifest` 在新目录重放。若运行失败，先查看 `stage` 和 `reason`，保留原输出。

`measure` 先用空缓存跑冷启动，再热身一次，随后五个进程分别运行相同入口。
`timing/summary.json` 报告八世界 240 步的同步墙钟、范围及峰值显存采样。
计时含逐步状态读回，不含建模与压缩落盘。详见各次 `result.json` 的
`init_s`、`wall_s`、`write_s` 及 `console.log` 的编译记录。
`memory.csv` 记录该进程的显存，采样之间等待 0.1 s，短峰值可能漏采。
`pool_high_bytes` 单列 Warp 分配池高水位。五轮中位须 ≤ 5 s。进程显存采样和分配池高水位都须 ≤ 8 GiB。
极差超过中位数的 30% 或缺少显存样本时，计时记为 `not_evaluated`。
