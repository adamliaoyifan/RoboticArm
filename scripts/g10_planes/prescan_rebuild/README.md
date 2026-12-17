# R1948 预扫描未知列补全

对已选定高度的箱底，保留整列状态，另存从哪一层到箱顶连续可见空闲。这样能区分箱底下方的盲区、接触层缺测和箱体内的障碍。结果用于离线 P3 复核。原生占用、现场预扫描、正式支撑判据和执行权限保持原样。

## 复现

在 Orin 的本工作树根目录运行。使用 Python 3.10 和 NumPy。运行前核对 `inputs.sha256` 中的 R1948 原生数据、D47 差异、历史 Livox 高度和双向名义准入回执。输出必须是新目录。

```bash
set -e
code=scripts/g10_planes/prescan_rebuild
base=$HOME/RoboticArm-master/docs/status/evidence/g7-prescan
yaw=$base/pr2-yaw-20261217-1652/a
lidar=$HOME/RoboticArm-origin-master/docs/status/evidence/g10-r1948-p3-reconstruction-20261216/p3.npz
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -B -m pytest -q "$code"
out=$(mktemp -d "$base/columns-XXXXXX")
python3 -B "$code/complete_columns.py" "$yaw" "$lidar" "$out/first"
python3 -B "$code/complete_columns.py" "$yaw" "$lidar" "$out/second"
diff -qr "$out/first" "$out/second"
cat "$out/first/manifest.json"
```

## 读回补全层

O 为原图。D47 仅在内存中按归档修改 52 个高点。每份图有三个输出。

- `interval.npz` 按原始 [y,x] 存整舱投影。用 `numpy.load(path, allow_pickle=False)` 读取。检查 `observed_sha256` 对应原生体素，`native_sha256` 对应当前变体，`collision_map` 对应同批窗口。数据层号从内底板起算，每层 10 mm。只有 `[clear_from[y,x], stop)` 由原图连续空闲体素覆盖。两端相等表示没有这段证据。禁止用下界推断物面高度。
- `columns.jsonl` 只列出保留窗口内去重后的未知列。箱底 770 mm，箱体向上覆盖到第 98 层下界。仅当 [760,980) mm 在原图和当前图上逐格均空闲时，`observed_noncontact` 为真，支撑面积贡献为零。仅靠删除红点才满足的列标为 `hypothetical_noncontact`，仍计入未决。Livox 高度来自早期录包，按其所在体素与原图核对。缺测、冲突、未经确认的回波均不得当作接触或净空凭据。
- `windows.jsonl` 区分原始未知列数和区间未决列数。A、B 的 DWH 保留位置各查 90° 和 270°。用连续箱底与原生网格的相交面积复算同层接触，误差超过 1e-9 时停止。正式首拒因和布尔值来自锁定的逐方向回执。剩余未知列为零也不能签发放置请求。

其他高度或夹具扫掠须从原体素单独计算。该目录不包含可恢复的 `map.checkpoint`。
