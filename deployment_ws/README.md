# 实机代码 — Real-robot runtime (`deployment_ws`)

**实机代码 (site / real-cell).** This tree is not part of the Gazebo
simulation stack. Do not treat it as a replacement for
`src/luggage_perception` canonical preprocessor configs.

The site D555 launch (host-stamp JPEG/PNG) and
`src/luggage_perception/config/preprocessor_d555_live.yaml` are two
preprocessor setups. Live pick A/B is:

- **A** `preprocessor_d555_live.yaml` — motion gate on, pair 5 ms
- **B** `preprocessor_d555_site.yaml` — humble site thresholds, wall clock

Do not pass `preprocessor_d555_replay.yaml` into a live pick graph
(`use_sim_time` is true; bag replay only).

No-GPU cell procedure: [`docs/status/site_no_gpu_verify.md`](../docs/status/site_no_gpu_verify.md).
`hardware_pick.sh` defaults `semantic_device:=cpu` when `nvidia-smi` fails.
Mid-360 overlay is required: `./scripts/setup_livox_driver.sh` then `source livox_ws/env.sh`
(gitignored local build; `record_site.sh` / `hardware_pick.sh` refuse to start without it).

TCP execution for the real Elfin lives here, as a sibling colcon
workspace next to the luggage stack (`src/`). Build it from
`deployment_ws/` so site CPS/D555 nodes stay separate from simulation.

| Path | ROS | Build | Role |
|---|---|---|---|
| `src/elfin_trajectory_executor` | Humble or Jazzy | `colcon` | `FollowJointTrajectory` via Huayan CPS |
| `src/luggage_orin_bringup` | Humble | production build | Orin pickup and LiDAR map owner |

## Orin 本地 Pick 记录

在 Orin 上用 `./scripts/orin_perception.sh pickup_mode:=event pickup_in_process:=true`
启动事件驱动感知。这个组合默认在 `~/robotarm_bags/picks/` 按请求保存图像、内参、
掩码和感知返回的吸附位姿，不依赖常规 rosbag 订阅。加 `pickup_evidence_dir:=disabled`
可关闭。直接运行原命令仍是连续模式。详见[数据内容和校验方法](../src/luggage_perception/pickup_evidence.md)。

## Use one LiDAR map across two hosts

The default hardware profile starts its local map. For the two-host profile,
build both installations from the same revision. Use the same ROS domain,
clock, robot model, `scene_tf_config`, `cargo_map_resolution_m` and
`observer_config_file`. Match the file contents on both hosts.

1. On Orin, run `./scripts/orin_perception.sh --with-map` from `deployment_ws`.
   The launch starts the existing Mid-360 PointCloud2 driver. If the driver
   is already running, pass `start_livox:=false`. For calibrated structure
   filtering supply both `structure_calibration_file` and
   `structure_sensor_mount_id`. The launch derives the geometry hash from the scene.
2. On the planning host, add `map_owner:=external start_d555:=false start_perception:=false`
   to the hardware packing or pickup launch. Keep scene TF, joint states and
   the vacuum controller on this host. The controller must confirm the unloaded
   startup state before the map accepts scans. Readers check the owner identity
   on queries. Losing the connection never starts a fallback map.
3. To capture the running sensors and map receipts on Orin, source the same
   ROS environment. Run `./scripts/record_site.sh --attach -n CASE_NAME`.
   Ctrl+C stops only the recorder. The standalone `pendant` and `real`
   recording modes manage their own drivers. Keep them off the live graph.
   Replay historical Livox CustomMsg bags in a separate domain with
   `elfin_trajectory_executor replay_site.launch.py`.

For a local scan replay, launch `ros2 launch luggage_orin_bringup orin_mapping.launch.py start_livox:=false start_d555:=false start_perception:=false`.
Supply TF, joint states, the payload barrier and stamped PointCloud2 scans
on that domain. The map uses the same native frontend as hardware packing.

The procedure below targets a **Jazzy-only site host** (`/opt/ros/jazzy`),
not every machine using this repository. The main luggage workspace targets
Humble. Select the executor's supported ROS distribution for the actual host
and keep its shell/build overlay separate; do not source Humble and Jazzy
overlays in the same shell.

Site worksheet: copy [`config/site_vars.yaml.example`](config/site_vars.yaml.example)
to `config/site_vars.yaml` and fill measured IPs / geometry.

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=7
# FollowJointTrajectory lives here; required on a Jazzy-only host:
#   sudo apt install ros-jazzy-control-msgs
cd deployment_ws
python3 scripts/check_site.py --init
python3 scripts/check_site.py          # Gate 0: NIC + ping
eval "$(python3 scripts/check_site.py --export)"
python3 scripts/check_gate1.py         # CPS import + TCP port
bash scripts/run_gate1_sim_handshake.sh  # 2° FJT + READY_FOR_NEXT, no Gazebo

colcon build --packages-select elfin_trajectory_executor
source install/setup.bash

# Real arm: no Gazebo. Only after ping succeeds and a person is on e-stop.
ros2 launch elfin_trajectory_executor jazzy_real.launch.py

# Other terminal, same ROS_DOMAIN_ID. Blocks until the arm finishes.
ros2 run elfin_trajectory_executor send_joint_trajectory --delta-deg 2 --and-back
```

Hardware TF (after Gate 1 `/joint_states` is live):

```bash
ros2 launch luggage_description scene_hardware.launch.py \
  scene_tf_config:=/abs/path/to/measured/scene_tf.yaml
```

Mid-360:

```bash
./scripts/setup_livox_driver.sh
source livox_ws/env.sh   # overlay + Livox-SDK2 rpath
python3 scripts/check_gate2.py
ros2 launch luggage_description mid360.launch.py \
  user_config_path:=/abs/path/to/MID360s_config.json
```

D435 + weights (Gate 3):

```bash
bash ../src/luggage_perception/scripts/download_yolo_world.sh
bash ../src/luggage_perception/scripts/setup_clip_vendor.sh
python3 scripts/check_gate3.py
ros2 launch luggage_perception realsense_d435.launch.py
ros2 run luggage_perception dump_camera_frames.py --out ~/robotarm_site_frames
```

`real.launch.py` is the same graph as `jazzy_real.launch.py`.

## Jazzy vs Humble

They conflict if mixed in one process or one DDS graph:

- This machine has no `/opt/ros/humble`. The luggage stack was written for
  Humble (Python 3.10, Gazebo Fortress). Jazzy is Python 3.12 and Harmonic.
- Do not `source /opt/ros/humble` then overlay Jazzy, or the reverse.
- Do not run `luggage_gazebo/sim_world.launch.py` on Jazzy expecting the
  Humble Fortress launch to work.
- Give the Humble Docker stack and this Jazzy executor **different
  `ROS_DOMAIN_ID`s** if both are up on the same LAN.
- The executor package itself is distro-light (`rclpy` + `control_msgs`)
  and is the Jazzy real-robot target. Full luggage closed-loop on Jazzy
  lives on `origin/ros2_jazzy` (`elfin_jazzy_ws`), not this launch.

## Execution handshake

The planner/test client **must wait for the FollowJointTrajectory result**.
That result is the only "you may start the next step" signal.

```text
client                         executor
  |-- send_goal -------------->|
  |<-- accepted ---------------|
  |<-- feedback (joints) ------|   (motion in progress)
  |<-- result SUCCEEDED -------|   ready_for_next
  |-- next goal -------------->|
```

| Channel | Type | Use |
|---|---|---|
| `/elfin_arm_controller/follow_joint_trajectory` | action | **Sequencing.** Next step only if status is SUCCEEDED and `error_code` is SUCCESSFUL. |
| `/trajectory_executor/events` | `std_msgs/String` JSON, transient-local | Observers. `ready_for_next` is true only on `"event":"succeeded"`. |
| `/trajectory_executor/status` | `idle` / `executing` / `error` | Debug. Do **not** sequence on `idle`. |
| `/joint_states` | 100 Hz | FK / RViz. Not a completion signal. |

`send_joint_trajectory` prints `READY_FOR_NEXT` only after a successful
result. Cancel, abort, timeout, or reject must not continue the pipeline.

Do not start Gazebo, `zero_joint_state_publisher`, or EtherCAT together
with this executor: they publish competing `/joint_states`.

## Site blockers on this host (2026-09-02)

`scripts/check_site.py` last report: `enp0s31f6` is DOWN, ICMP to
`192.168.0.10` fails, no D435 on USB, no NVIDIA GPU. TCP `192.168.0.10:10003`
answered once — treat that as untrusted until wired ping works. Do not send
the hardware 2° FJT until ping is green and someone is on the e-stop.

Livox needs a second NIC on `192.168.1.0/24` and the sensor serial suffix in
`MID360s_config.json`. YOLO/CLIP weights are on disk; semantic overlay uses
`device: cpu` until `nvidia-smi` works.

## Shared launch configuration lookup

`record_site.launch.py` and `overlay_livox_d555.launch.py` use
`elfin_trajectory_executor.site_config_paths`. Explicit `MID360_CONFIG` and
`SCENE_TF_CONFIG` are tried first, followed by the existing prefix/share
candidates and a source checkout discovered relative to the module.
No personal home-directory fallback is required; relocated site checkouts can
use the explicit environment variables.
