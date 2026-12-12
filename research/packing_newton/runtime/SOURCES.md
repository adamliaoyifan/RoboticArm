# N1 来源和使用边界

N1 从空场景创建数学平面与立方体。没有导入、复制或再分发下列两个仓库的代码和资产。
历史自测列供定位，本次没有运行历史环境。N1 的独立自测命令见[安装说明](README.md)。

## 已安装模块

版本和许可来自发行包的 METADATA。第三方组件保留原包中的许可与通知。

| 模块和来源 | 固定版本和许可 | N1 用途及自测 |
|---|---|---|
| [newton](https://pypi.org/project/newton/1.6.1/) | 1.6.1，Apache-2.0 | ModelBuilder、碰撞与 SolverXPBD，verify N1 测自由落体与跨世界隔离 |
| [warp-lang](https://pypi.org/project/warp-lang/1.17.0/) | 1.17.0，Apache-2.0 | CUDA 探测、首步核计时和内存池，probe 与 verify N1 |
| [numpy](https://pypi.org/project/numpy/2.5.5/) | 2.5.5，BSD-3-Clause、0BSD、MIT、Zlib、CC0-1.0 | 姿态、速率与 NPZ，最低点单测与 verify N1 |
| PyPI 构建工具 | setuptools 81.0.0 和 wheel 0.48.0 均为 MIT，packaging 26.4 为 Apache-2.0 或 BSD-2-Clause | 离线构建与 uv pip check |
| PyPI 测试工具 | pytest 9.2.0、iniconfig 2.3.1、pluggy 1.7.0 均为 MIT，pygments 2.21.0 为 BSD-2-Clause | test_packing_n1.py |

主机另需 NVIDIA 驱动和 nvidia-smi。纯 Newton 的 XPBD 路径不加载 Isaac Lab、MJWarp 或外部模型。
本次核验范围止于独立运行环境，箱体物性、机器人运动与部署资产留给后续适配。

## Shaki_s20

核对[源码清单](https://github.com/AliciaSuiseiko/RoboticArm/blob/3b5d3bcdfe6243cc11e7c7439e759eef41dd6c15/research/shaki_s20/source_manifest.json)
和[归属说明](https://github.com/AliciaSuiseiko/RoboticArm/blob/3b5d3bcdfe6243cc11e7c7439e759eef41dd6c15/research/shaki_s20/THIRD_PARTY.md)。
该快照未对继承代码、CAD 或 SDK 统一授权。清单列出外部模型
`ludan0414/RoboticArm@1f0600802ed6c4b7beb4b4187aba4c2f299449b6` 和
`NVlabs/curobo@78fd485fa82d9b9a063fb4985e371814587e666a`，均未打包。

| experiments 下的模块 | 缺失资产及使用限制 | 历史检查入口 |
|---|---|---|
| s20_greedy_async_20261023 的 batch_endpoints、gpu_contacts、curobo_v2_collision | 几何、模型与第三方依赖需另取，接触查询不能证明落稳 | benchmark_frontend.py |
| s20_online_mixed8_20261024 的 four20_sparse_cycle、straight_place/async_execute | 缺 runtime13 和现场标定。[释放分支](https://github.com/AliciaSuiseiko/RoboticArm/blob/3b5d3bcdfe6243cc11e7c7439e759eef41dd6c15/research/shaki_s20/experiments/s20_online_mixed8_20261024/straight_place/async_execute.py#L70-L73) 把持箱姿态写入固定表，N1 排除此路径 | s20-contact-sim |
| 同目录的 straight_place/batch_pose_ik、deployment、perception | 需匹配 CAD、观察记录和 YOLO 权重，硬件另需厂商 SDK | straight_place/benchmark_sparse.py、s20 plan、perception/cpu_audit.py |

## elfin_e2e

只读核对 `elfin_e2e@b8c7074d234989e4f0dec926460ff21562f42b57` 的
`training/packing_world_model/packing_world_model`。该目录与仓库根目录未找到覆盖
这些模块的许可声明。相邻训练包的许可不能代用。下表测试位于同一项目的 `tests/`。

| 模块 | 外部依赖及使用限制 | 自测入口 |
|---|---|---|
| channel_gpu_vector_env、channel_gpu_vector_state | 几何向量环境需要布局和队列，几何结果不证明接触或可达 | test_channel_gpu_vector_cuda.py、test_channel_gpu_vector_state.py |
| gpu_box_scene、gpu_box_physics | 场景与给定工具运动需另供，CPU MuJoCo 与 MJWarp 分开 | test_gpu_box_physics.py、test_gpu_box_cuda.py |
| gpu_box_isaaclab | 外部 Isaac Lab、Newton 与 MJWarp，同拓扑批次、重置和恢复另需匹配场景 | test_gpu_box_isaaclab.py |
| rail_isaaclab | 需要 S20 碰撞球与运动轨迹，只驱动给定关节曲线 | test_rail_isaaclab_cuda.py |
