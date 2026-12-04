# 2026-11-17 -- 当前源码 O 端三箱验收

- role: test
- agent: codex
- model: gpt-5
- cli: codex
- status: open
- parent: current-three-box-acceptance-20261117
- subtask: THREE-BOX-O
- revision: cb3513fd8e810dbc5d20a03b1b2e6148841acae5

## Summary

当前源码的 12 个生产闭包包已按依赖顺序重新配置、构建和安装；开始冻结的源码哈希与安装后哈希一致。完整三箱运行未开始：本受限执行环境的 Gazebo 启动硬门要求 NVIDIA 渲染器，而 `nvidia-smi` 无法连接驱动。运行器在生成配置前停止，未产生 readiness、driver 或任一箱的轨迹/执行结果。

首次构建尝试的 `colcon` 在 `elfin_control` 配置后停滞，未产生完成回执；对同一包的直接 CMake build/install 通过。为避免将停滞作为通过，后续采用逐包 CMake 的等价顺序构建，并复核安装后的消息接口和 Python 导入。逐包安装缺少 colcon 根级索引，因此只从同一包的已保存前代安装复制其运行时依赖索引；包内容、IDL 生成物和 Python 模块均来自本次构建。该路径是当前安装闭包的构建证据，不是生产 `colcon` 脚本的通过证据。

## Verification

- `scripts/production/build.sh --evidence .../build01`: 未通过；`colcon` 在 `elfin_control` 配置后无包完成事件，人工中断并保留日志。
- 12 个包按依赖顺序执行 CMake configure/build/install：全部通过；`build02_manual_receipt.json` 记录 `concurrent_changes=[]`。
- `scripts/production/run.sh ... ros2 pkg prefix ...`：`luggage_msgs`、`luggage_gazebo` 均从新的 `install-production` 解析；Python 导入同样指向新前缀。
- `ros2 interface list`：`luggage_msgs/srv/GetCurrentBox` 存在；已退役 `OperatorPrompt`、`PlanNextCargoView`、`EvaluateCargoViews` 不存在。
- 三箱启动：首次因默认 `~/.ros/log` 只读，在 ROS 探针前停止；重定向至 `/tmp` 后，`three_box02/launch.log` 记录 GPU 硬门失败，运行器结果为 `INCOMPLETE`，`residuals_after=[]`。`scripts/stop_sim.sh` 确认没有遗留栈。

## Result

- blocked: 当前受限环境缺少可用 NVIDIA 驱动，无法启动完整 Gazebo；没有三箱通过或失败结果可以判定。

## Pointers

- `docs/status/evidence/current_three_box_acceptance/20261117/build02_manual_receipt.json`
- `docs/status/evidence/current_three_box_acceptance/20261117/manual_build02/summary.log`
- `docs/status/evidence/current_three_box_acceptance/20261117/three_box02/manifest.json`
- `docs/status/evidence/current_three_box_acceptance/20261117/three_box02/launch.log`
- `docs/agents/discuss/2026-11-17_1229_current-three-box-acceptance.md`
