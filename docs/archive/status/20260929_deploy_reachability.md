# 部署场景可达性采样结论

日期：2026-09-29

这次核对的是部署箱位下的碰撞感知可达种子，以及规划时箱子尺寸和末端硬件怎么进入碰撞。关节种子在 `.npz` 里。旁边的 YAML 只记录网格、场景哈希和统计。

## 部署箱位和仿真不是同一套种子

仿真 `scene_tf.yaml` 的集装箱在世界系 `[1.5, 0, 0]`、yaw 0。部署文件 `src/luggage_description/config/scene_tf_deploy.yaml` 的集装箱在 `[-1.5, 0.6, 0]`、yaw π。相对 `elfin_base_link` 约为 `[0.60, 1.50, -0.86]`、yaw `+π/2`。

可达种子是在这个相对位姿下求出来的关节角。换场景不能沿用。部署采样写在 `src/luggage_planning/data/reachability_atlas_deploy/`，运行参数在 `src/luggage_planning/config/atlas_runtime_deploy.yaml`。不传 `atlas_runtime_config` 时仍用仿真目录 `data/reachability_atlas`。

部署时两份一起给：

- `scene_tf_config:=.../scene_tf_deploy.yaml`
- `atlas_runtime_config:=.../atlas_runtime_deploy.yaml`

`sim_world.launch.py` 把当前场景文件传给运动规划和放置规划。`hardware_pick.launch.py` 增加了 `atlas_runtime_config`，并把 `scene_tf_config` 传给运动规划。

`task_reachable_deploy.yaml` 是 IKFast 运动学网格，不检查手臂与箱壁碰撞，规划不读它。

## 采样规则

方法是 `scripts/build_reachability_atlas_humble.py` 包住的 opening wavefront。逆解用 `offline_ik.refine_to_pose`，目标是 `suction_contact_frame`。`tool_down_tolerance` 为 0：吸盘法线沿基座 −Z，不朝下的解不算可达。

碰撞用已启动场景的 `/check_state_validity`，机器人模型是 `elfin_s20_with_camera`。网格在 `container_link`，0.15 m，10×14×10，朝向 0 和 π/2，共 2800 格。场景哈希 `98313fb8b30e51521a4c45a829ff6d5d`。

和箱壁做碰撞的末端零件：

| 零件 | 碰撞体 |
|---|---|
| `suction_panel` | 五块碰撞 STL |
| `eef_mount_adapter` | `arm_realsense_v1.3.stl` |
| D555 | `camera_link` 上 167×42×48 mm 盒子。`d555_link` 与它对齐，自身没有体积 |
| Mid-360 | `mid360_mount_frame` 上 65×65×60 mm 壳体，2026-09-29 补上 |

这四件和手臂之间的固定接触在 `S20_with_camera.srdf` / `S30_with_camera.srdf` 里关掉。它们和集装箱的碰撞仍然有效。Gazebo 生成模型时去掉 Mid-360 碰撞体，避免 360° 雷达打到自己；MoveIt 保留。

2026-09-29 按上述规则重采的部署结果：

| Atlas | 可达格 | 比例 |
|---|---|---|
| 空载 | 340 | 0.1214 |
| 0.55×0.40×0.25 | 200 | 0.0714 |
| 0.70×0.45×0.28 | 190 | 0.0679 |
| 0.80×0.50×0.32 | 185 | 0.0661 |

补上 Mid-360 壳体后，空载可达格从 341 变为 340。仿真目录里的旧 atlas 还没有按这个壳体重采。

`container_tf_tuner` 改写部署箱位之后，哈希会失配，需要按同一流程重采样。

## 实机箱子尺寸怎么来

规划事先不知道这只箱子的精确尺寸。三档 payload atlas 是参考包络，不是“这次抓的就是这个箱子”。

宽和深来自顶面深度点上的矩形，不是 YOLO 框的像素宽高。实机动态顶面先用 YOLO 框圈出区域，再从对齐深度里取出箱面连通块，拟合成接近水平的平面，用凸包做最小面积矩形。`width` 是长边，`depth` 是短边。这条路径里 PCA 只提供朝向对照。仿真旧路径是已分割货物点云上的 RANSAC 水平面，PCA 给朝向初值，再在 ±20° 内搜最小矩形。

高度是顶面 `top_z` 减去测到的支撑面 `support_z`。支撑面没测到时高度为 0，`height_valid` 为假，抓取和 MoveIt 都不用这个尺寸。目录箱子尺寸不填进这次估计。

在线选择：测量宽、深、高之后，取每一边都盖住实测值、体积又最小的那一档。比 0.80×0.50×0.32 还大时用最大这一档。还没有测量时，运动规划用节点默认包络 0.55×0.40×0.25。

## MoveIt 规划时的箱子

抓取挂上箱子之后，MoveIt 碰撞用的是这只箱子的实测宽、深、高。硬件抓取会话把 `DetectedLuggage` 的尺寸挂到 `suction_contact_frame`。仿真真空吸附用 `/luggage/current_box` 的测量值走同一条规划场景接口。之后的 MoveIt 请求保持 `start_state.is_diff`，挂着的盒子留在场景里。

那三档 atlas 不代替这个碰撞盒。它们只按实测尺寸挑选逆解种子。运动规划还会用同一组实测尺寸，在 MoveIt 之外沿轨迹扫货图占用。

## 相关文件

- `src/luggage_description/config/scene_tf_deploy.yaml`
- `src/luggage_planning/config/atlas_runtime_deploy.yaml`
- `src/luggage_planning/data/reachability_atlas_deploy/`
- `src/luggage_description/urdf/eef_sensor_mount.urdf.xacro`
- `src/luggage_description/scripts/gazebo_urdf_utils.py`
- `docs/architecture/eef_sensor_frames.md`
