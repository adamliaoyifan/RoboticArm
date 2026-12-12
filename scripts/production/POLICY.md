# 从一个难例开始比较放箱策略

从仓库根目录运行。Gazebo 仍是默认整机入口。Newton 的单箱体闭环可批量比较放箱位置。它在每次落稳后重新生成三帧合成 LiDAR 返回，通过已安装的 O 重建观测，下一箱用当前观测重新准入。每次重扫建立独立的局部图，跨箱关联使用 generation、采集时戳和内容摘要。这里没有复用录制中首放以后的点云。

| 需要回答的问题 | 入口与结果 |
|---|---|
| 同一张图上这组权重将怎样排序 | `packing_failure.py rank`。给出模型回执、窗口、排序和历史派发。只有完整窗口能反事实重排 |
| 第一次放的位置变了，下一箱会不会受阻 | `packing-newton episode`。输出逐箱动作、物理轨迹、观测、准入和终止原因 |
| 对哪些布局有收益 | `packing_compare.py` 和 `packing_policy_audit.py`。按相同箱序和扰动配对，分别统计完整三箱、稳定新增体积和首次动作分歧 |
| 机械臂和控制是否通过 | [S20 路径复核](../../research/packing_newton/arm/README.md)、[仿真控制](../../research/packing_newton/devices/README.md)和[整机端口](../../research/packing_newton/cell/README.md)单独验证。箱体级结果不能授权运动 |

## 准备一次测试

Humble、Newton、训练或推理分开安装。先完成 [Newton 安装](../../research/packing_newton/runtime/README.md)、[学习包安装及 WA 和 WB 导出](../../research/packing_learning/README.md)或 [PPO 训练环境](../../research/packing_learning/training/README.md)。使用支持当前模型架构的推理包。更新后结束旧会话。

在新的 Humble 终端中，设定下列变量。工作树必须已有独立的生产安装，使用 `scripts/production/build.sh` 和 `check_install.py` 检查。卫星工作树缺少感知资产时，向构建脚本传入 `--semantic-assets-source` 指向完整资产目录。O 的离线适配器依赖本工作树安装的原生库。

```bash
source scripts/setup/env.sh
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export PACKING_NEWTON_BIN="$NEWTON_ENV/bin/packing-newton"
export PACKING_ML_EXECUTABLE="$MODEL_ENV/bin/packing-ml"
export W="$RELEASE/model.safetensors"
export RUN="$PRIMARY/docs/status/evidence/newton_policy/PE-v1/local/$(git rev-parse HEAD)/$(date +%Y%m%d-%H%M%S)"
mkdir -p "$RUN"
```

`PRIMARY` 是主工作区，`NEWTON_ENV` 和 `MODEL_ENV` 是两个独立虚拟环境的绝对路径，`RELEASE` 是导出的权重目录。使用当前模型的 `model.json`、`model.safetensors` 和 `vectors.json`。每次以新目录启动，保留原始记录和权重。WA、WB 分别学习不同的 X 方向偏好，只用于验证接线。要评估新训练的模型，把 `W` 指向其发布件。

## 选择会话

| 排序 | 命令行 | 限制 |
|---|---|---|
| 原生 | 不传参数或 `--position-ranker native` | 不带权重。保留原有搜索和布局策略，不启动模型进程 |
| 学习 | `--position-ranker learned --policy-weights "$W"` | 全部有效位置按分数降序，平分按稳定位置 ID |
| 混合 | `--position-ranker hybrid --policy-weights "$W"` | 只重排原生前四个位置，后缀不变 |

ROS launch 和 profile 对应 `operation_position_ranker` 和 `operation_policy_weights`。显式切换 native 清除继承的权重。学习或混合只支持 batched、canonical。硬件外层保留既有默认值，使用学习排序时要明确搜索模式。现有 `operation_placement_policy` 的 legacy、priority 仍分别生效。按原规则执行层准入、抓取绑定、轨迹认证和发放。冷启动回执须在接单前通过。进程超时、错误回应和模型错配会拒绝请求。回退时终止当前会话，用 native 启动新会话。

## 记录和重放

在获准的仿真任务中，给 [rehearsal.py](rehearsal.py) 和 [simulation.py](simulation.py) 同时增加 `--record-position-decisions` 和所选排序参数。其余参数按 [PE-v1 的 Z](../../research/packing_newton/POLICY_PLAN.md) 执行。单次日志位于运行目录内的 `position_decisions/<请求摘要>/`。磁盘监控启动后不能在运行目录旁新建日志目录。独立 Prepare 可用 `ELFIN_POSITION_DECISIONS` 指定目标。两者都与专用采集战役 `ELFIN_PLACEMENT_COLLECTION` 互斥。

```bash
scripts/production/run.sh /usr/bin/python3 scripts/production/packing_failure.py import \
  --run "$REQUEST_FOLDER" --out "$RUN/index"
scripts/production/run.sh /usr/bin/python3 scripts/production/packing_failure.py inspect --case "$RUN/index"
scripts/production/run.sh /usr/bin/python3 scripts/production/packing_failure.py rank \
  --case "$RUN/index" --position-ranker learned --policy-weights "$W" --out "$RUN/rank"
```

`REQUEST_FOLDER` 选含 `health.json`、`events.jsonl` 的完整请求目录。索引引用原始文件。进程中断时保留已写入的事件，缺完整健康回执的窗口仅供诊断。旧 v1 记录不具备游标摘要绑定，历史 X 只有部分派发。缺输入时查看拒绝原因，不从已派发的候选倒推完整窗口。

## 箱体级闭环

`C2` 指向 [C2 离线导出](../../research/packing_newton/OFFLINE.md) 的成功目录，其中包含 input.json、result.json 和重建结果。合成导出只有固定的 C2 输入可用。实机 OCC 本身不能给出遮挡面、质量、摩擦和独立复测。保留 [C1](../../research/packing_newton/cases/README.md) 的地图、准入、物理重建能力分级。

```bash
scripts/production/run.sh /usr/bin/python3 scripts/production/packing_episode_reference.py \
  --manifest "$C2/input.json" --out "$RUN/cases"
"$PACKING_NEWTON_BIN" episode --case "$RUN/cases/F0" --out "$RUN/native"
"$PACKING_NEWTON_BIN" episode --case "$RUN/cases/F0" --out "$RUN/learned" \
  --position-ranker learned --policy-weights "$W"
scripts/production/run.sh /usr/bin/python3 scripts/production/packing_compare.py \
  --suite Q --baseline native --position-ranker learned --policy-weights "$W" \
  --root "$RUN/cases" --workers 4 --seeds 0 --out "$RUN/paired"
scripts/production/run.sh /usr/bin/python3 scripts/production/packing_policy_audit.py \
  --run "$RUN/paired" --out "$RUN/recheck.json"
```

上例跑 8 对。去掉 `--seeds 0` 才覆盖 256 对，每组处理 legacy、priority 和指定排序。每个工作进程持有独立的模型、Newton 求解器与 O 观测进程。增加并发会同时增加 CPU、显存与磁盘压力。以 `summary.json` 的完整分母和逐世界证据复核，`NO_POSITION` 表示本次有界提案都未通过准入。真实空余容量和整臂可达性仍须单独验证。

恢复用对应箱数目录下的 `restore.json`，例如首放后 `$RUN/native/world-0-0/1/restore.json`。向同一 episode 命令增加 `--restore "$POINTER"` 并换新输出目录。恢复通过重演已接受前缀校验物理状态和后续观测，只支持非终止稳定边界。要改变首放，直接从同一初态选择另一排序器。F4 和 F5 是 [N3](../../research/packing_newton/physics/README.md) 给定动作的物理故障对照。

## 训练、恢复和导出

在仓库根目录使用训练环境的绝对可执行文件，保留上一步的案例目录和 Newton 进程入口。生成的 `training.json` 固定八个训练族和十六个校准族。训练侧只见合格位置、公开特征和有效掩码。任务使用合成箱体及理想吸附。控制样例 `mode=control` 不会产生真实物理步。

```bash
ML="$TRAIN_ENV/bin/packing-ml"
"$ML" train --config "$RUN/cases/training.json" --out "$RUN/train"
"$ML" resume --checkpoint "$RUN/train/checkpoint.json"
"$ML" export --source "$RUN/train/resumed/training.json" --out "$RUN/ppo"
"$ML" check --weights "$RUN/ppo/model.safetensors" --vectors "$RUN/train/resumed/vectors.json"
export W="$RUN/ppo/model.safetensors"
```

最后用独立推理环境在留出 F1、F2 和 Q 上复核。报告模型、几何、输入、运行版本和资源。检查物理步、梯度、训练恢复和重排一致性后，才能判断是否值得继续训练。实机验收需要单独的操作授权和已采集的手扫、来箱与独立复测。
