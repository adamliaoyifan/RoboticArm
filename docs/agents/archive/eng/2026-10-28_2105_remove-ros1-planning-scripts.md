# 删除未安装的 ROS 1 规划脚本

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

从 `luggage_planning` 删除 15 个 `rospy` 脚本及其 `forward_shift_sweep.sh` 启动壳。这些文件不在 `install(PROGRAMS)` 中，仿真和实机 launch 不启动它们，测试不导入它们。PF-A1 审计对缺失的 ROS 1 路径直接跳过。现用 ROS 2 节点和默认关闭的 v2 服务路径未改。

## Pointers

- `src/luggage_planning/CMakeLists.txt`
- `src/luggage_gazebo/launch/sim_world.launch.py`
- `src/luggage_planning/launch/hardware_pick.launch.py`
